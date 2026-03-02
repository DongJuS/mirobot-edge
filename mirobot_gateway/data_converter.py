"""
data_converter.py
-----------------
Mirobot 데이터를 Modbus Holding Register 포맷으로 변환하는 모듈.

## Modbus 16-bit Holding Register 변환 전략

float/integer 데이터를 16-bit unsigned word로 변환:

  1. 관절 각도 (float, -180.00 ~ 180.00 deg)
     → x100 스케일링 후 int16 변환
     → 예: -45.75° → -4575 (0xEE21 as uint16)
     → 레지스터 주소: 40001~40006 (J1~J6)

  2. 엔드이펙터 위치 (float, mm)
     → x10 스케일링 후 int16 변환
     → 예: 123.4mm → 1234
     → 레지스터 주소: 40007~40009 (X, Y, Z)

  3. 엔드이펙터 자세 (float, -180~180 deg)
     → x100 스케일링
     → 레지스터 주소: 40010~40012 (Roll, Pitch, Yaw)

  4. 그리퍼 (float, 0~35 mm)
     → x10 스케일링
     → 레지스터 주소: 40013

  5. 상태 플래그 (bitmask)
     → bit0: connected, bit1: moving, bit2: error, bit3: llm_active
     → 레지스터 주소: 40014

  6. 타임스탬프 (Unix time, 32-bit → 2개의 16-bit word)
     → 레지스터 주소: 40015 (low), 40016 (high)

  7. LLM 명령 상태
     → 0=idle, 1=processing, 2=done, 3=error
     → 레지스터 주소: 40017
"""

import struct
import time
import math
from dataclasses import dataclass, field
from typing import Optional
import logging

from .mirobot_interface import MirobotJointData

logger = logging.getLogger(__name__)

# ────────────────────────────────────────────────
# Register Map (0-indexed Modbus address)
# Modbus 표준: Holding Register = 40001+address
# ────────────────────────────────────────────────
REG_J1          = 0   # 40001: J1 angle x100
REG_J2          = 1   # 40002: J2 angle x100
REG_J3          = 2   # 40003: J3 angle x100
REG_J4          = 3   # 40004: J4 angle x100
REG_J5          = 4   # 40005: J5 angle x100
REG_J6          = 5   # 40006: J6 angle x100
REG_EE_X        = 6   # 40007: End-effector X x10 (mm)
REG_EE_Y        = 7   # 40008: End-effector Y x10 (mm)
REG_EE_Z        = 8   # 40009: End-effector Z x10 (mm)
REG_EE_ROLL     = 9   # 40010: End-effector Roll x100 (deg)
REG_EE_PITCH    = 10  # 40011: End-effector Pitch x100 (deg)
REG_EE_YAW      = 11  # 40012: End-effector Yaw x100 (deg)
REG_GRIPPER     = 12  # 40013: Gripper x10 (mm)
REG_STATUS      = 13  # 40014: Status bitmask
REG_TS_LOW      = 14  # 40015: Timestamp low 16-bit
REG_TS_HIGH     = 15  # 40016: Timestamp high 16-bit
REG_LLM_STATUS  = 16  # 40017: LLM command status
REG_PUMP_PWM    = 17  # 40018: Pump PWM (0~255)
REG_VALVE_PWM   = 18  # 40019: Valve PWM (0~255)

TOTAL_REGISTERS = 30  # 총 레지스터 수 (여유 포함)


# 상태 플래그 비트 정의
class StatusBit:
    CONNECTED   = 1 << 0  # bit0: Mirobot 연결됨
    MOVING      = 1 << 1  # bit1: 로봇 이동 중
    ERROR       = 1 << 2  # bit2: 오류 발생
    LLM_ACTIVE  = 1 << 3  # bit3: LLM 명령 처리 중


# LLM 상태 코드
class LLMStatus:
    IDLE        = 0
    PROCESSING  = 1
    DONE        = 2
    ERROR       = 3


@dataclass
class EndEffectorPose:
    """포워드 키네마틱스로 계산된 엔드이펙터 자세."""
    x: float = 0.0      # mm
    y: float = 0.0      # mm
    z: float = 0.0      # mm
    roll: float = 0.0   # deg
    pitch: float = 0.0  # deg
    yaw: float = 0.0    # deg


@dataclass
class ModbusRegisterBlock:
    """
    Modbus Holding Register 블록.
    30개의 16-bit unsigned word 배열로 구성.
    """
    registers: list[int] = field(default_factory=lambda: [0] * TOTAL_REGISTERS)
    last_updated: float = field(default_factory=time.time)

    def get(self, address: int) -> int:
        """레지스터 값 읽기 (0-indexed address)."""
        if 0 <= address < len(self.registers):
            return self.registers[address]
        raise IndexError(f"Register address {address} out of range (0~{len(self.registers)-1})")

    def set(self, address: int, value: int):
        """레지스터 값 쓰기. uint16 범위로 클램프."""
        if 0 <= address < len(self.registers):
            self.registers[address] = value & 0xFFFF  # uint16 마스킹
        else:
            raise IndexError(f"Register address {address} out of range")

    def to_list(self) -> list[int]:
        """pymodbus에 전달할 uint16 리스트 반환."""
        return list(self.registers)


class DataConverter:
    """
    Mirobot 데이터 → Modbus Register Block 변환기.

    스케일링 규칙:
    - 각도(deg): x100 스케일링 → int16 → uint16 (2의 보수)
    - 거리(mm):  x10  스케일링 → int16 → uint16
    - 비트플래그: 직접 저장
    """

    @staticmethod
    def float_to_int16_scaled(value: float, scale: int = 100) -> int:
        """
        float → int16 변환 (스케일링 후).
        int16 범위: -32768 ~ 32767
        uint16로 저장 시: -32768 → 0x8000, -1 → 0xFFFF
        """
        scaled = round(value * scale)
        # int16 클램프
        scaled = max(-32768, min(32767, scaled))
        # 2의 보수 uint16로 변환
        if scaled < 0:
            return scaled + 65536  # (0x10000 + scaled)
        return scaled

    @staticmethod
    def uint16_to_signed(value: int) -> int:
        """uint16 → int16 역변환 (디버깅용)."""
        if value > 32767:
            return value - 65536
        return value

    @staticmethod
    def timestamp_to_registers(ts: float) -> tuple[int, int]:
        """
        Unix timestamp(float)를 2개의 16-bit 레지스터로 분할.
        big-endian 방식: high word first, low word second.
        """
        ts_int = int(ts)
        low  = ts_int & 0xFFFF
        high = (ts_int >> 16) & 0xFFFF
        return low, high

    @classmethod
    def joint_data_to_registers(
        cls,
        joint_data: MirobotJointData,
        status_flags: int = StatusBit.CONNECTED,
        llm_status: int = LLMStatus.IDLE,
        ee_pose: Optional[EndEffectorPose] = None,
        pump_pwm: int = 0,
        valve_pwm: int = 0,
    ) -> ModbusRegisterBlock:
        """
        MirobotJointData를 Modbus Register Block으로 변환.

        Args:
            joint_data: 파싱된 관절 각도 데이터
            status_flags: 상태 비트플래그
            llm_status: LLM 명령 처리 상태
            ee_pose: 엔드이펙터 자세 (없으면 forward kinematics 계산)

        Returns:
            ModbusRegisterBlock: 30개 레지스터 블록
        """
        block = ModbusRegisterBlock()

        # 1. 관절 각도 변환 (x100 스케일링)
        angles = joint_data.to_list()
        for i, angle in enumerate(angles):
            block.set(REG_J1 + i, cls.float_to_int16_scaled(angle, scale=100))
            logger.debug(f"J{i+1}: {angle:.2f}° → reg[{i}] = {block.get(i)} (0x{block.get(i):04X})")

        # 2. 엔드이펙터 자세
        if ee_pose is None:
            ee_pose = simple_forward_kinematics(joint_data)

        block.set(REG_EE_X,     cls.float_to_int16_scaled(ee_pose.x,     scale=10))
        block.set(REG_EE_Y,     cls.float_to_int16_scaled(ee_pose.y,     scale=10))
        block.set(REG_EE_Z,     cls.float_to_int16_scaled(ee_pose.z,     scale=10))
        block.set(REG_EE_ROLL,  cls.float_to_int16_scaled(ee_pose.roll,  scale=100))
        block.set(REG_EE_PITCH, cls.float_to_int16_scaled(ee_pose.pitch, scale=100))
        block.set(REG_EE_YAW,   cls.float_to_int16_scaled(ee_pose.yaw,   scale=100))

        # 3. 그리퍼 (x10 스케일링)
        block.set(REG_GRIPPER, cls.float_to_int16_scaled(joint_data.gripper, scale=10))

        # 4. 상태 플래그
        block.set(REG_STATUS, status_flags & 0xFFFF)

        # 5. 타임스탬프
        ts_low, ts_high = cls.timestamp_to_registers(joint_data.timestamp)
        block.set(REG_TS_LOW,  ts_low)
        block.set(REG_TS_HIGH, ts_high)

        # 6. LLM 상태
        block.set(REG_LLM_STATUS, llm_status & 0xFFFF)

        # 7. Pump / Valve PWM (0~255)
        block.set(REG_PUMP_PWM, max(0, min(255, int(pump_pwm))))
        block.set(REG_VALVE_PWM, max(0, min(255, int(valve_pwm))))

        block.last_updated = time.time()
        return block

    @classmethod
    def decode_registers(cls, block: ModbusRegisterBlock) -> dict:
        """
        Modbus Register Block을 사람이 읽을 수 있는 딕셔너리로 디코딩.
        디버깅 및 모니터링용.
        """
        def s16(addr): return cls.uint16_to_signed(block.get(addr))

        ts_low  = block.get(REG_TS_LOW)
        ts_high = block.get(REG_TS_HIGH)
        timestamp = (ts_high << 16) | ts_low

        return {
            "joints": {
                f"j{i+1}": s16(REG_J1 + i) / 100.0
                for i in range(6)
            },
            "end_effector": {
                "x":     s16(REG_EE_X)     / 10.0,
                "y":     s16(REG_EE_Y)     / 10.0,
                "z":     s16(REG_EE_Z)     / 10.0,
                "roll":  s16(REG_EE_ROLL)  / 100.0,
                "pitch": s16(REG_EE_PITCH) / 100.0,
                "yaw":   s16(REG_EE_YAW)   / 100.0,
            },
            "gripper_mm":   s16(REG_GRIPPER) / 10.0,
            "status_flags": block.get(REG_STATUS),
            "status": {
                "connected":   bool(block.get(REG_STATUS) & StatusBit.CONNECTED),
                "moving":      bool(block.get(REG_STATUS) & StatusBit.MOVING),
                "error":       bool(block.get(REG_STATUS) & StatusBit.ERROR),
                "llm_active":  bool(block.get(REG_STATUS) & StatusBit.LLM_ACTIVE),
            },
            "timestamp":    timestamp,
            "llm_status":   block.get(REG_LLM_STATUS),
            "pump_pwm":     block.get(REG_PUMP_PWM),
            "valve_pwm":    block.get(REG_VALVE_PWM),
        }


def simple_forward_kinematics(joint_data: MirobotJointData) -> EndEffectorPose:
    """
    Mirobot 6축 간략화된 포워드 키네마틱스.

    실제 DH 파라미터 기반 계산 대신, Mirobot 전용 근사값 사용.
    정확한 키네마틱스는 별도 라이브러리(ikpy, robotics-toolbox) 연동 권장.

    Mirobot 링크 길이 (mm):
      - L1: 베이스 높이 = 174mm
      - L2: 상완 = 135mm
      - L3: 전완 = 147mm
      - L4: 손목 = 70mm (엔드이펙터까지)
    """
    d2r = math.radians

    # 링크 길이 (mm) - Mirobot 실제 사양 기준
    L1 = 174.0   # 베이스 높이
    L2 = 135.0   # 상완
    L3 = 147.0   # 전완
    L4 = 70.0    # 손목

    j1 = d2r(joint_data.j1)
    j2 = d2r(joint_data.j2)
    j3 = d2r(joint_data.j3)

    # 간략 평면 키네마틱스 (XZ 평면 기준)
    r_shoulder = L2 * math.cos(j2)
    r_elbow    = L3 * math.cos(j2 + j3)
    r_wrist    = L4 * math.cos(j2 + j3 + d2r(joint_data.j5))

    r_total = r_shoulder + r_elbow + r_wrist
    z_shoulder = L2 * math.sin(j2)
    z_elbow    = L3 * math.sin(j2 + j3)
    z_wrist    = L4 * math.sin(j2 + j3 + d2r(joint_data.j5))
    z_total    = L1 + z_shoulder + z_elbow + z_wrist

    x = r_total * math.cos(j1)
    y = r_total * math.sin(j1)
    z = z_total

    # 오리엔테이션은 단순 합산 (근사)
    roll  = joint_data.j4 + joint_data.j6
    pitch = joint_data.j2 + joint_data.j3 + joint_data.j5
    yaw   = joint_data.j1

    return EndEffectorPose(x=x, y=y, z=z, roll=roll, pitch=pitch, yaw=yaw)
