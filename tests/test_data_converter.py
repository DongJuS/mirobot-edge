"""
tests/test_data_converter.py
-----------------------------
데이터 변환 모듈 단위 테스트.
pytest 실행: pytest tests/ -v
"""

import time
import pytest
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mirobot_gateway.mirobot_interface import MirobotJointData, MirobotRawData, MirobotParser
from mirobot_gateway.data_converter import (
    DataConverter, ModbusRegisterBlock,
    REG_J1, REG_J2, REG_J3, REG_J4, REG_J5, REG_J6,
    REG_STATUS, REG_LLM_STATUS, REG_TS_LOW, REG_TS_HIGH,
    StatusBit, LLMStatus, TOTAL_REGISTERS,
)


class TestMirobotParser:
    """Mirobot ASCII 파서 테스트."""

    def test_parse_standard_angle_response(self):
        """표준 각도 응답 파싱 테스트."""
        raw = MirobotRawData(
            raw_line="Angle: A1:10.50 A2:-5.20 A3:30.00 A4:0.00 A5:15.75 A6:-90.00"
        )
        result = MirobotParser.parse(raw)

        assert result is not None
        assert result.is_valid is True
        assert abs(result.j1 - 10.50) < 0.001
        assert abs(result.j2 - (-5.20)) < 0.001
        assert abs(result.j3 - 30.00) < 0.001
        assert abs(result.j4 - 0.00) < 0.001
        assert abs(result.j5 - 15.75) < 0.001
        assert abs(result.j6 - (-90.00)) < 0.001

    def test_parse_home_position(self):
        """홈 포지션 (모두 0) 파싱 테스트."""
        raw = MirobotRawData(
            raw_line="Angle: A1:0.00 A2:0.00 A3:0.00 A4:0.00 A5:0.00 A6:0.00"
        )
        result = MirobotParser.parse(raw)
        assert result is not None
        assert all(abs(getattr(result, f"j{i}")) < 0.001 for i in range(1, 7))

    def test_parse_invalid_line(self):
        """파싱 불가 라인 처리 테스트."""
        raw = MirobotRawData(raw_line="ok T:0")
        result = MirobotParser.parse(raw)
        assert result is None

    def test_parse_empty_line(self):
        """빈 라인 처리 테스트."""
        raw = MirobotRawData(raw_line="")
        result = MirobotParser.parse(raw)
        assert result is None

    def test_parse_with_gripper(self):
        """그리퍼 포함 응답 파싱 테스트."""
        raw = MirobotRawData(
            raw_line="Angle: A1:45.00 A2:0.00 A3:0.00 A4:0.00 A5:0.00 A6:0.00 Gripper:15.50"
        )
        result = MirobotParser.parse(raw)
        assert result is not None
        assert abs(result.gripper - 15.50) < 0.001


class TestDataConverter:
    """Modbus 데이터 변환 테스트."""

    def _make_joint_data(self, j1=0, j2=0, j3=0, j4=0, j5=0, j6=0, gripper=0) -> MirobotJointData:
        return MirobotJointData(
            j1=j1, j2=j2, j3=j3, j4=j4, j5=j5, j6=j6,
            gripper=gripper, is_valid=True
        )

    def test_float_to_int16_positive(self):
        """양수 float → int16 변환 테스트."""
        # 90.00° → 9000
        result = DataConverter.float_to_int16_scaled(90.00, scale=100)
        assert result == 9000

    def test_float_to_int16_negative(self):
        """음수 float → uint16 변환 테스트 (2의 보수)."""
        # -45.75° × 100 = -4575 → 0xFFFF - 4575 + 1 = 60961
        result = DataConverter.float_to_int16_scaled(-45.75, scale=100)
        assert result == 65536 - 4575  # = 60961

    def test_uint16_to_signed_roundtrip(self):
        """int16 ↔ uint16 왕복 변환 테스트."""
        for original in [-180.0, -90.0, -45.5, 0.0, 45.5, 90.0, 180.0]:
            encoded = DataConverter.float_to_int16_scaled(original, scale=100)
            decoded = DataConverter.uint16_to_signed(encoded) / 100.0
            assert abs(decoded - original) < 0.01, f"Failed for {original}: got {decoded}"

    def test_joint_data_to_registers_home(self):
        """홈 포지션 레지스터 변환 테스트."""
        joint_data = self._make_joint_data()
        block = DataConverter.joint_data_to_registers(joint_data)

        # 모든 관절 레지스터가 0이어야 함
        for i in range(6):
            assert block.get(REG_J1 + i) == 0, f"J{i+1} should be 0"

    def test_joint_data_to_registers_values(self):
        """실제 각도 값 레지스터 변환 테스트."""
        joint_data = self._make_joint_data(j1=90.0, j2=-45.0, j3=30.5)
        block = DataConverter.joint_data_to_registers(joint_data)

        # J1 = 90.0° → 9000
        assert block.get(REG_J1) == 9000

        # J2 = -45.0° → 65536 - 4500 = 61036
        assert block.get(REG_J2) == 65536 - 4500

        # J3 = 30.5° → 3050
        assert block.get(REG_J3) == 3050

    def test_total_register_count(self):
        """레지스터 블록 크기 검증."""
        joint_data = self._make_joint_data()
        block = DataConverter.joint_data_to_registers(joint_data)
        assert len(block.to_list()) == TOTAL_REGISTERS

    def test_status_flags(self):
        """상태 플래그 레지스터 테스트."""
        joint_data = self._make_joint_data()
        flags = StatusBit.CONNECTED | StatusBit.LLM_ACTIVE
        block = DataConverter.joint_data_to_registers(
            joint_data, status_flags=flags
        )
        assert block.get(REG_STATUS) == flags

    def test_llm_status_register(self):
        """LLM 상태 레지스터 테스트."""
        joint_data = self._make_joint_data()
        block = DataConverter.joint_data_to_registers(
            joint_data, llm_status=LLMStatus.PROCESSING
        )
        assert block.get(REG_LLM_STATUS) == LLMStatus.PROCESSING

    def test_timestamp_split(self):
        """타임스탬프 2개 레지스터 분할 테스트."""
        ts = 1700000000.0  # 고정 타임스탬프
        low, high = DataConverter.timestamp_to_registers(ts)
        ts_int = int(ts)
        assert low  == ts_int & 0xFFFF
        assert high == (ts_int >> 16) & 0xFFFF
        # 재조합
        recovered = (high << 16) | low
        assert recovered == ts_int

    def test_decode_registers_roundtrip(self):
        """인코딩 → 디코딩 왕복 테스트."""
        joint_data = self._make_joint_data(j1=45.0, j2=-30.0, j3=60.0, gripper=10.0)
        block = DataConverter.joint_data_to_registers(joint_data)
        decoded = DataConverter.decode_registers(block)

        assert abs(decoded["joints"]["j1"] - 45.0) < 0.01
        assert abs(decoded["joints"]["j2"] - (-30.0)) < 0.01
        assert abs(decoded["joints"]["j3"] - 60.0) < 0.01
        assert abs(decoded["gripper_mm"] - 10.0) < 0.1

    def test_uint16_boundary(self):
        """uint16 경계값 테스트 (오버플로우 방지)."""
        # 최대값 clamp 테스트 (32767 = 327.67°, 스케일 100)
        val = DataConverter.float_to_int16_scaled(400.0, scale=100)
        assert 0 <= val <= 65535, f"Out of uint16 range: {val}"

        # 최솟값 clamp 테스트
        val = DataConverter.float_to_int16_scaled(-400.0, scale=100)
        assert 0 <= val <= 65535, f"Out of uint16 range: {val}"


class TestModbusRegisterBlock:
    """ModbusRegisterBlock 클래스 테스트."""

    def test_default_initialization(self):
        block = ModbusRegisterBlock()
        assert len(block.registers) == TOTAL_REGISTERS
        assert all(v == 0 for v in block.registers)

    def test_set_get(self):
        block = ModbusRegisterBlock()
        block.set(0, 1234)
        assert block.get(0) == 1234

    def test_uint16_masking(self):
        """uint16 마스킹 테스트 (음수 입력 시 마스킹)."""
        block = ModbusRegisterBlock()
        block.set(0, -1)  # 음수 → 0xFFFF = 65535
        assert block.get(0) == 65535

    def test_out_of_range_raises(self):
        block = ModbusRegisterBlock()
        with pytest.raises(IndexError):
            block.set(TOTAL_REGISTERS + 1, 0)
        with pytest.raises(IndexError):
            block.get(TOTAL_REGISTERS + 1)

    def test_to_list(self):
        block = ModbusRegisterBlock()
        block.set(5, 9999)
        lst = block.to_list()
        assert isinstance(lst, list)
        assert len(lst) == TOTAL_REGISTERS
        assert lst[5] == 9999


if __name__ == "__main__":
    pytest.main([__file__, "-v", "--tb=short"])
