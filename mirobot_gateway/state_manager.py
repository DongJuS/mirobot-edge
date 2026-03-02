"""
state_manager.py
----------------
시스템 전체 공유 상태 관리 모듈.

asyncio 기반 비동기 락을 활용하여 thread-safe 상태 공유.
여러 비동기 태스크(수신, 변환, 전송, LLM 처리) 간 데이터 일관성 보장.

상태 흐름:
  Mirobot Interface → [AsyncQueue] → Parser/Converter → SharedState
                                                        ↓
  Modbus Server ← [직접 참조] ← SharedState ← LLM Controller
"""

import asyncio
import time
import logging
import re
from dataclasses import dataclass, field
from typing import Optional, AsyncIterator
from contextlib import asynccontextmanager

from .mirobot_interface import MirobotJointData
from .data_converter import (
    ModbusRegisterBlock, DataConverter, StatusBit, LLMStatus,
    TOTAL_REGISTERS
)
from .llm_controller import JointCommand

logger = logging.getLogger(__name__)

_PUMP_RE = re.compile(r"Pump PWM\s*:\s*(\d+)", re.IGNORECASE)
_VALVE_RE = re.compile(r"Valve PWM\s*:\s*(\d+)", re.IGNORECASE)


@dataclass
class SystemStatus:
    """시스템 전체 상태 스냅샷."""
    # 연결 상태
    mirobot_connected: bool = False
    modbus_running: bool = False
    llm_ready: bool = False

    # 로봇 데이터
    last_joint_data: Optional[MirobotJointData] = None
    last_register_block: Optional[ModbusRegisterBlock] = None
    pump_pwm: int = 0
    valve_pwm: int = 0

    # LLM 상태
    llm_status: int = LLMStatus.IDLE
    last_llm_command: Optional[JointCommand] = None
    last_llm_error: Optional[str] = None

    # 통계
    total_data_received: int = 0
    total_commands_sent: int = 0
    total_llm_calls: int = 0
    system_start_time: float = field(default_factory=time.time)

    @property
    def uptime_seconds(self) -> float:
        return time.time() - self.system_start_time

    @property
    def status_flags(self) -> int:
        """Modbus 상태 플래그 bitmask 계산."""
        flags = 0
        if self.mirobot_connected:
            flags |= StatusBit.CONNECTED
        if self.last_joint_data and (time.time() - self.last_joint_data.timestamp < 1.0):
            flags |= StatusBit.MOVING   # 1초 이내 데이터 수신 = 활성 상태
        if self.llm_status == LLMStatus.PROCESSING:
            flags |= StatusBit.LLM_ACTIVE
        return flags


class SharedStateManager:
    """
    비동기 공유 상태 관리자.

    모든 컴포넌트의 중앙 상태 허브 역할.
    asyncio.Lock 기반 동시성 제어.
    """

    def __init__(self):
        self._status = SystemStatus()
        self._lock = asyncio.Lock()
        # 상태 변경 이벤트 (구독자에게 알림)
        self._update_event = asyncio.Event()
        # 원시 데이터 큐 (Mirobot → Parser)
        self._raw_data_queue: asyncio.Queue = asyncio.Queue(maxsize=100)
        # 명령 큐 (LLM → Mirobot)
        self._command_queue: asyncio.Queue = asyncio.Queue(maxsize=10)

    @asynccontextmanager
    async def _locked(self) -> AsyncIterator[SystemStatus]:
        """상태 락 컨텍스트 매니저."""
        async with self._lock:
            yield self._status
            self._update_event.set()
            self._update_event.clear()

    # ─── 상태 읽기 (락 없이 빠른 읽기) ───

    @property
    def status(self) -> SystemStatus:
        """현재 상태 스냅샷 (읽기 전용)."""
        return self._status

    def get_current_joints(self) -> Optional[dict]:
        """현재 관절 각도 딕셔너리 반환."""
        jd = self._status.last_joint_data
        if jd and jd.is_valid:
            return {
                "j1": jd.j1, "j2": jd.j2, "j3": jd.j3,
                "j4": jd.j4, "j5": jd.j5, "j6": jd.j6,
            }
        return None

    # ─── 상태 업데이트 ───

    async def update_joint_data(
        self,
        joint_data: MirobotJointData,
        pump_pwm: Optional[int] = None,
        valve_pwm: Optional[int] = None,
    ):
        """Mirobot으로부터 새 관절 데이터 수신 시 호출."""
        async with self._locked() as s:
            s.last_joint_data = joint_data
            s.total_data_received += 1
            if pump_pwm is not None:
                s.pump_pwm = max(0, min(255, int(pump_pwm)))
            if valve_pwm is not None:
                s.valve_pwm = max(0, min(255, int(valve_pwm)))
            if not s.mirobot_connected:
                s.mirobot_connected = True
                logger.info("Mirobot connection established (first data received)")

            # Modbus 레지스터 블록 갱신
            s.last_register_block = DataConverter.joint_data_to_registers(
                joint_data=joint_data,
                status_flags=s.status_flags,
                llm_status=s.llm_status,
                pump_pwm=s.pump_pwm,
                valve_pwm=s.valve_pwm,
            )

        logger.debug(
            f"State updated: J1={joint_data.j1:.1f}° J2={joint_data.j2:.1f}° "
            f"(total: {self._status.total_data_received})"
        )

    async def set_mirobot_connected(self, connected: bool):
        async with self._locked() as s:
            prev = s.mirobot_connected
            s.mirobot_connected = connected
            if prev != connected:
                logger.info(f"Mirobot connection status: {'CONNECTED' if connected else 'DISCONNECTED'}")

    async def set_modbus_running(self, running: bool):
        async with self._locked() as s:
            s.modbus_running = running

    async def set_llm_status(self, status: int, command: Optional[JointCommand] = None):
        async with self._locked() as s:
            s.llm_status = status
            if command:
                s.last_llm_command = command
                s.total_llm_calls += 1

    async def set_llm_error(self, error: str):
        async with self._locked() as s:
            s.llm_status = LLMStatus.ERROR
            s.last_llm_error = error

    async def increment_command_count(self):
        async with self._locked() as s:
            s.total_commands_sent += 1

    # ─── 큐 인터페이스 ───

    @property
    def raw_data_queue(self) -> asyncio.Queue:
        """Mirobot raw data → Parser 큐."""
        return self._raw_data_queue

    @property
    def command_queue(self) -> asyncio.Queue:
        """LLM 명령 → Mirobot 전송 큐."""
        return self._command_queue

    async def wait_for_update(self, timeout: float = 1.0) -> bool:
        """상태 업데이트 대기 (폴링 대신 이벤트 기반)."""
        try:
            await asyncio.wait_for(self._update_event.wait(), timeout=timeout)
            return True
        except asyncio.TimeoutError:
            return False

    # ─── 진단 및 모니터링 ───

    def get_diagnostics(self) -> dict:
        """시스템 진단 정보 반환."""
        s = self._status
        jd = s.last_joint_data

        diag = {
            "uptime_sec": round(s.uptime_seconds, 1),
            "mirobot_connected": s.mirobot_connected,
            "modbus_running": s.modbus_running,
            "llm_ready": s.llm_ready,
            "total_data_received": s.total_data_received,
            "total_commands_sent": s.total_commands_sent,
            "total_llm_calls": s.total_llm_calls,
            "data_rate_hz": round(
                s.total_data_received / max(s.uptime_seconds, 1), 1
            ),
            "llm_status": {
                0: "idle", 1: "processing", 2: "done", 3: "error"
            }.get(s.llm_status, "unknown"),
            "queue_sizes": {
                "raw_data": self._raw_data_queue.qsize(),
                "command": self._command_queue.qsize(),
            },
            "pump_pwm": s.pump_pwm,
            "valve_pwm": s.valve_pwm,
        }

        if jd:
            diag["last_joint_data"] = {
                "j1": round(jd.j1, 2),
                "j2": round(jd.j2, 2),
                "j3": round(jd.j3, 2),
                "j4": round(jd.j4, 2),
                "j5": round(jd.j5, 2),
                "j6": round(jd.j6, 2),
                "age_ms": round((time.time() - jd.timestamp) * 1000, 1),
            }

        if s.last_llm_command:
            cmd = s.last_llm_command
            diag["last_llm_command"] = {
                "input": cmd.raw_input,
                "j1": cmd.j1,
                "reasoning": cmd.reasoning[:100],
            }

        return diag


# ────────────────────────────────────────────────
# 처리 파이프라인 태스크들
# ────────────────────────────────────────────────

def _extract_pwm_values(raw_line: str) -> tuple[Optional[int], Optional[int]]:
    """Raw ASCII line에서 Pump/Valve PWM이 있으면 추출."""
    pump_match = _PUMP_RE.search(raw_line)
    valve_match = _VALVE_RE.search(raw_line)
    pump_pwm = int(pump_match.group(1)) if pump_match else None
    valve_pwm = int(valve_match.group(1)) if valve_match else None
    return pump_pwm, valve_pwm


async def data_processing_pipeline(
    state: SharedStateManager,
    modbus_server,  # ModbusTCPServer 인스턴스
):
    """
    Mirobot 원시 데이터 → 파싱 → 변환 → Modbus 업데이트 파이프라인.

    SharedStateManager의 raw_data_queue에서 데이터를 꺼내
    파싱/변환 후 Modbus 서버와 공유 상태를 업데이트합니다.
    """
    from .mirobot_interface import MirobotParser

    logger.info("Data processing pipeline started")

    while True:
        try:
            # raw 데이터 큐에서 꺼내기 (최대 0.5초 대기)
            raw_data = await asyncio.wait_for(
                state.raw_data_queue.get(),
                timeout=0.5,
            )

            # 파싱
            joint_data = MirobotParser.parse(raw_data)
            if joint_data is None:
                logger.debug(f"Parse failed for: {raw_data.raw_line!r}")
                state.raw_data_queue.task_done()
                continue

            # 공유 상태 업데이트
            pump_pwm, valve_pwm = _extract_pwm_values(raw_data.raw_line)
            await state.update_joint_data(
                joint_data,
                pump_pwm=pump_pwm,
                valve_pwm=valve_pwm,
            )

            # Modbus 레지스터 업데이트
            register_block = state.status.last_register_block
            if register_block and modbus_server.is_running:
                modbus_server.update_registers(register_block)

            state.raw_data_queue.task_done()

        except asyncio.TimeoutError:
            # 타임아웃은 정상 - 데이터 없음
            continue
        except asyncio.CancelledError:
            logger.info("Data processing pipeline cancelled")
            break
        except Exception as e:
            logger.error(f"Pipeline error: {e}", exc_info=True)
            await asyncio.sleep(0.1)


async def command_dispatch_pipeline(
    state: SharedStateManager,
    mirobot_interface,  # MirobotSerialInterface 또는 WiFiInterface
):
    """
    LLM 명령 큐 → Mirobot G-code 전송 파이프라인.
    """
    from .mirobot_interface import build_move_command, build_gripper_command

    logger.info("Command dispatch pipeline started")

    while True:
        try:
            command: JointCommand = await asyncio.wait_for(
                state.command_queue.get(),
                timeout=1.0,
            )

            # G-code 명령 생성
            gcode = build_move_command(
                j1=command.j1, j2=command.j2, j3=command.j3,
                j4=command.j4, j5=command.j5, j6=command.j6,
                speed=command.speed,
            )

            # Mirobot으로 전송
            success = mirobot_interface.send_command(gcode)

            # 그리퍼 별도 처리
            if command.gripper is not None:
                gripper_cmd = build_gripper_command(command.gripper)
                mirobot_interface.send_command(gripper_cmd)

            if success:
                await state.increment_command_count()
                await state.set_llm_status(LLMStatus.DONE, command)
                logger.info(
                    f"Command dispatched: J1={command.j1:.1f}° | "
                    f"Reason: {command.reasoning[:60]}"
                )
            else:
                await state.set_llm_error("Failed to send command to Mirobot")

            state.command_queue.task_done()

        except asyncio.TimeoutError:
            continue
        except asyncio.CancelledError:
            logger.info("Command dispatch pipeline cancelled")
            break
        except Exception as e:
            logger.error(f"Command dispatch error: {e}", exc_info=True)
            await asyncio.sleep(0.1)
