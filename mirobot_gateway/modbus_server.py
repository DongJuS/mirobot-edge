"""
modbus_server.py
----------------
Modbus TCP 서버 모듈.

pymodbus 3.x 기반으로 포트 5002에서 Listen.
Edge 서버(폴링 클라이언트)에게 Holding Register 데이터 제공.

## Modbus TCP 프레임 구조
  MBAP Header (7 bytes) + PDU
  - Transaction ID: 2 bytes
  - Protocol ID:    2 bytes (always 0x0000)
  - Length:         2 bytes
  - Unit ID:        1 byte
  PDU:
  - Function Code:  1 byte (0x03 = Read Holding Registers)
  - Start Address:  2 bytes
  - Quantity:       2 bytes

## Edge 서버 폴링 예시 (Modbus TCP 클라이언트)
  client.read_holding_registers(address=0, count=30, unit=1)
  → 40001~40030 의 현재 로봇 상태 반환
"""

import asyncio
import logging
import time
from typing import Optional

from pymodbus.server import StartAsyncTcpServer
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext
from pymodbus.datastore import ModbusSequentialDataBlock
from pymodbus.device import ModbusDeviceIdentification

from .data_converter import ModbusRegisterBlock, TOTAL_REGISTERS

logger = logging.getLogger(__name__)


def _build_device_identity() -> ModbusDeviceIdentification:
    """Modbus 장치 식별 정보 설정."""
    identity = ModbusDeviceIdentification()
    identity.VendorName       = "MirobotEdge"
    identity.ProductCode      = "MIROBOT-GW"
    identity.VendorUrl        = "https://github.com/mirobot-edge"
    identity.ProductName      = "Mirobot Edge Gateway"
    identity.ModelName        = "MEG-001"
    identity.MajorMinorRevision = "1.0.0"
    return identity


def _build_initial_datastore() -> ModbusServerContext:
    """
    pymodbus 데이터스토어 초기화.

    Modbus 레지스터 유형:
    - co: Coils (0x, 1-bit, R/W)
    - di: Discrete Inputs (1x, 1-bit, R)
    - hr: Holding Registers (4x, 16-bit, R/W)  ← 우리가 사용
    - ir: Input Registers (3x, 16-bit, R)
    """
    # Holding Register 블록 초기화 (모두 0으로 시작)
    hr_block = ModbusSequentialDataBlock(
        address=0,                          # 시작 주소 (0-indexed)
        values=[0] * TOTAL_REGISTERS,       # 초기값 모두 0
    )

    slave_context = ModbusSlaveContext(
        co=ModbusSequentialDataBlock(0, [0] * 10),   # Coils
        di=ModbusSequentialDataBlock(0, [0] * 10),   # Discrete Inputs
        hr=hr_block,                                  # Holding Registers (핵심)
        ir=ModbusSequentialDataBlock(0, [0] * 10),   # Input Registers
        zero_mode=True,   # 주소 0-indexed 사용
    )

    return ModbusServerContext(slaves={1: slave_context}, single=False)


class ModbusTCPServer:
    """
    비동기 Modbus TCP 서버.

    공유 데이터스토어를 통해 외부에서 레지스터 값을 업데이트하면
    폴링 클라이언트(Edge 서버)가 즉시 읽을 수 있습니다.
    """

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 5002,
        unit_id: int = 1,
    ):
        self.host = host
        self.port = port
        self.unit_id = unit_id
        self._context: Optional[ModbusServerContext] = None
        self._server_task: Optional[asyncio.Task] = None
        self._running = False
        self._update_count = 0
        self._last_update_time: float = 0.0

    @property
    def is_running(self) -> bool:
        return self._running

    @property
    def context(self) -> Optional[ModbusServerContext]:
        return self._context

    def update_registers(self, block: ModbusRegisterBlock):
        """
        Modbus Holding Register 데이터 업데이트.

        로봇 데이터 수신 시마다 호출되어 레지스터를 갱신.
        pymodbus 내부 락을 통해 thread-safe 보장.

        Args:
            block: 변환된 Modbus Register Block (30개 uint16 값)
        """
        if self._context is None:
            logger.warning("ModbusTCPServer not started yet, cannot update registers")
            return

        try:
            slave = self._context[self.unit_id]
            # setValues(function_code=3(HR), address=0, values=[...])
            # pymodbus v3.x API: fc=3 for Holding Registers
            slave.setValues(
                fc_as_hex=0x03,   # Function Code 3: Holding Registers
                address=0,
                values=block.to_list(),
            )
            self._update_count += 1
            self._last_update_time = time.time()
            logger.debug(
                f"Modbus HR updated: {block.to_list()[:6]} ... "
                f"(update #{self._update_count})"
            )
        except Exception as e:
            logger.error(f"Modbus register update error: {e}", exc_info=True)

    def read_registers(self) -> list[int]:
        """
        현재 Holding Register 값 읽기 (디버깅/모니터링용).
        """
        if self._context is None:
            return [0] * TOTAL_REGISTERS
        try:
            slave = self._context[self.unit_id]
            return slave.getValues(fc_as_hex=0x03, address=0, count=TOTAL_REGISTERS)
        except Exception as e:
            logger.error(f"Modbus register read error: {e}")
            return [0] * TOTAL_REGISTERS

    def get_stats(self) -> dict:
        """서버 통계 반환."""
        return {
            "host": self.host,
            "port": self.port,
            "unit_id": self.unit_id,
            "is_running": self._running,
            "update_count": self._update_count,
            "last_update": self._last_update_time,
            "uptime_sec": time.time() - self._start_time if self._running else 0,
        }

    async def start(self):
        """
        비동기 Modbus TCP 서버 시작.
        asyncio.create_task()로 백그라운드 실행 권장.
        """
        self._context = _build_initial_datastore()
        identity = _build_device_identity()
        self._running = True
        self._start_time = time.time()

        logger.info(f"Modbus TCP Server starting on {self.host}:{self.port}")
        logger.info(f"Holding Registers: 40001~40{TOTAL_REGISTERS:04d} available for polling")

        try:
            await StartAsyncTcpServer(
                context=self._context,
                identity=identity,
                address=(self.host, self.port),
            )
        except Exception as e:
            logger.error(f"Modbus server error: {e}", exc_info=True)
            self._running = False
            raise
        finally:
            self._running = False

    async def stop(self):
        """서버 중지."""
        self._running = False
        if self._server_task and not self._server_task.done():
            self._server_task.cancel()
            try:
                await self._server_task
            except asyncio.CancelledError:
                pass
        logger.info("Modbus TCP Server stopped")


# ────────────────────────────────────────────────
# Edge 서버용 Modbus TCP 클라이언트 예시 코드
# (실제 Edge 서버 구현 참고용)
# ────────────────────────────────────────────────

EDGE_CLIENT_EXAMPLE = '''
"""
Edge 서버에서 Mirobot 데이터를 폴링하는 예시 코드.
pymodbus 클라이언트로 5002 포트에서 데이터 수신.
"""
import asyncio
from pymodbus.client import AsyncModbusTcpClient

async def poll_robot_data(gateway_ip: str = "192.168.1.100"):
    """게이트웨이에서 100ms마다 로봇 상태 폴링."""
    async with AsyncModbusTcpClient(gateway_ip, port=5002) as client:
        while True:
            result = await client.read_holding_registers(
                address=0,    # 40001 시작
                count=30,     # 30개 레지스터
                slave=1,
            )
            if not result.isError():
                regs = result.registers
                # 관절 각도 디코딩 (int16, x100 스케일)
                def s16(v): return v - 65536 if v > 32767 else v
                joints = {
                    f"J{i+1}": s16(regs[i]) / 100.0
                    for i in range(6)
                }
                print(f"Robot joints: {joints}")

                # 상태 플래그
                status = regs[13]
                print(f"Connected: {bool(status & 0x01)}, Moving: {bool(status & 0x02)}")

            await asyncio.sleep(0.1)  # 100ms 폴링

if __name__ == "__main__":
    asyncio.run(poll_robot_data("127.0.0.1"))
'''
