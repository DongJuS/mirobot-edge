"""
gateway.py
----------
Mirobot Edge Gateway - 핵심 게이트웨이 스크립트

[동작 흐름]
  Mirobot ASCII 데이터 수신 (시리얼 or 시뮬레이션)
    → ASCII 파싱 (MirobotParser)
    → float/int 변환 (DataConverter, x100 스케일링)
    → Modbus 권장 포맷으로 변환 (uint16 레지스터)
    → Windows RAM에 저장 (ModbusSequentialDataBlock)
    → port 5002 Listen (Edge 서버가 폴링 가능)

[설정]
  LISTEN_DURATION = True   → 무한 실행 (Ctrl+C로 종료)
  LISTEN_DURATION = 10     → 10초 후 자동 종료

[실행]
  python gateway.py
  python gateway.py --duration 30
  python gateway.py --duration true
  python gateway.py --serial COM3        (실제 Mirobot 연결)
  python gateway.py --simulate           (가상 데이터)
"""

import asyncio
import sys
import time
import math
import logging
import argparse
import threading
from typing import Union

# ─── 로깅 설정 ───────────────────────────────────────────────────────────────
# Windows cp949 터미널에서 한글/특수문자 깨짐 방지
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")
if hasattr(sys.stderr, "reconfigure"):
    sys.stderr.reconfigure(encoding="utf-8")

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    handlers=[logging.StreamHandler(sys.stdout)],
)
logger = logging.getLogger("gateway")

# ─── 내부 모듈 ────────────────────────────────────────────────────────────────
from mirobot_gateway.mirobot_interface import MirobotParser, MirobotRawData, MirobotJointData
from mirobot_gateway.data_converter import DataConverter, ModbusRegisterBlock, StatusBit
from mirobot_gateway.modbus_server import ModbusTCPServer

# ─── 설정 ─────────────────────────────────────────────────────────────────────
MODBUS_HOST = "0.0.0.0"
MODBUS_PORT = 5002
SIMULATE_INTERVAL = 0.1   # 시뮬레이션 데이터 생성 주기 (100ms)
LOG_INTERVAL     = 1.0    # 메모리 로그 출력 주기 (1초)


# ─────────────────────────────────────────────────────────────────────────────
# RAM 메모리 저장소
# Python 딕셔너리가 곧 RAM. Modbus 서버의 DataBlock도 RAM에 올라감.
# ─────────────────────────────────────────────────────────────────────────────
class GatewayMemory:
    """
    게이트웨이 RAM 저장소.

    최신 관절 데이터와 레지스터 블록을 스레드 안전하게 보관.
    Modbus 서버 DataBlock과 함께 두 군데에 동일 데이터를 저장:
      1. self.latest_block  → Python dict (사람이 읽기 쉬운 형태)
      2. Modbus DataBlock   → uint16 배열 (Edge 서버가 폴링)
    """

    def __init__(self):
        self._lock = threading.Lock()
        self.latest_joint: MirobotJointData | None = None
        self.latest_block: ModbusRegisterBlock | None = None
        self.update_count: int = 0
        self.parse_error_count: int = 0
        self.start_time: float = time.time()

    def update(self, joint: MirobotJointData, block: ModbusRegisterBlock):
        with self._lock:
            self.latest_joint = joint
            self.latest_block = block
            self.update_count += 1

    def get_snapshot(self) -> dict:
        """현재 메모리 스냅샷 (로그 출력용)."""
        with self._lock:
            if self.latest_block is None:
                return {"status": "no data yet"}

            decoded = DataConverter.decode_registers(self.latest_block)
            uptime  = round(time.time() - self.start_time, 1)
            rate    = round(self.update_count / max(uptime, 1), 1)

            return {
                "uptime_sec":    uptime,
                "update_count":  self.update_count,
                "data_rate_hz":  rate,
                "parse_errors":  self.parse_error_count,
                **decoded,
            }

    def record_parse_error(self):
        with self._lock:
            self.parse_error_count += 1


# ─────────────────────────────────────────────────────────────────────────────
# 시뮬레이션: 가상 Mirobot ASCII 데이터 생성기
# ─────────────────────────────────────────────────────────────────────────────
def _make_simulated_ascii(t: float) -> str:
    """시간 t에 따른 사인파 기반 가상 Mirobot 응답 생성."""
    j1 = 45.0  * math.sin(t * 0.3)
    j2 = 30.0  * math.sin(t * 0.5 + 1.0)
    j3 = 60.0  * math.sin(t * 0.4 + 2.0)
    j4 = 90.0  * math.sin(t * 0.2 + 0.5)
    j5 = 20.0  * math.sin(t * 0.7 + 1.5)
    j6 = 160.0 * math.sin(t * 0.1)
    grip = 10.0 + 5.0 * math.sin(t * 0.2)
    return (
        f"Angle: A1:{j1:.2f} A2:{j2:.2f} A3:{j3:.2f} "
        f"A4:{j4:.2f} A5:{j5:.2f} A6:{j6:.2f} "
        f"Gripper:{grip:.1f}"
    )


# ─────────────────────────────────────────────────────────────────────────────
# 파이프라인: ASCII → 파싱 → 변환 → RAM 저장 → Modbus 업데이트
# ─────────────────────────────────────────────────────────────────────────────
def _process_ascii_line(
    raw_line: str,
    memory: GatewayMemory,
    modbus: ModbusTCPServer,
) -> bool:
    """
    ASCII 한 줄을 받아 파이프라인 전체 실행.

    Returns:
        True  = 정상 처리
        False = 파싱 실패
    """
    # Step 1: ASCII → MirobotJointData (float)
    raw = MirobotRawData(raw_line=raw_line)
    joint: MirobotJointData | None = MirobotParser.parse(raw)

    if joint is None:
        memory.record_parse_error()
        logger.debug(f"[PARSE FAIL] {raw_line!r}")
        return False

    # Step 2: MirobotJointData → ModbusRegisterBlock (uint16, x100 스케일)
    #   - float/int 변환은 DataConverter.float_to_int16_scaled() 사용
    #   - Modbus 권장: 16-bit Holding Register, 부호는 2의 보수
    status_flags = StatusBit.CONNECTED | StatusBit.MOVING
    block: ModbusRegisterBlock = DataConverter.joint_data_to_registers(
        joint_data=joint,
        status_flags=status_flags,
    )

    # Step 3: RAM에 저장 (GatewayMemory - Python dict 기반)
    memory.update(joint, block)

    # Step 4: Modbus DataBlock에도 동일 데이터 저장 (Edge 서버 폴링용)
    if modbus.is_running:
        modbus.update_registers(block)

    return True


# ─────────────────────────────────────────────────────────────────────────────
# 코루틴: 시뮬레이션 데이터 스트림
# ─────────────────────────────────────────────────────────────────────────────
async def simulation_loop(
    memory: GatewayMemory,
    modbus: ModbusTCPServer,
    stop_event: asyncio.Event,
):
    """가상 Mirobot 데이터를 주기적으로 생성해 파이프라인에 투입."""
    logger.info("[SIMULATE] 가상 Mirobot 데이터 스트림 시작 (사인파 모션)")
    t = 0.0
    while not stop_event.is_set():
        line = _make_simulated_ascii(t)
        _process_ascii_line(line, memory, modbus)
        t += SIMULATE_INTERVAL
        await asyncio.sleep(SIMULATE_INTERVAL)


# ─────────────────────────────────────────────────────────────────────────────
# 코루틴: 시리얼 연결 데이터 스트림
# ─────────────────────────────────────────────────────────────────────────────
async def serial_loop(
    port: str,
    memory: GatewayMemory,
    modbus: ModbusTCPServer,
    stop_event: asyncio.Event,
):
    """실제 Mirobot 시리얼 포트에서 데이터 수신."""
    import serial as pyserial

    logger.info(f"[SERIAL] {port} 연결 시도 중...")
    try:
        ser = pyserial.Serial(port=port, baudrate=115200, timeout=1.0)
        logger.info(f"[SERIAL] {port} 연결 성공")
    except pyserial.SerialException as e:
        logger.error(f"[SERIAL] 연결 실패: {e}")
        stop_event.set()
        return

    loop = asyncio.get_event_loop()
    buffer = ""

    def _read_line() -> str | None:
        try:
            if ser.in_waiting > 0:
                chunk = ser.read(ser.in_waiting).decode("ascii", errors="replace")
                return chunk
        except pyserial.SerialException as e:
            logger.error(f"[SERIAL] 읽기 오류: {e}")
        return None

    # 관절 각도 쿼리 명령
    QUERY_CMD = b"?Angle\r\n"
    while not stop_event.is_set():
        try:
            ser.write(QUERY_CMD)
        except pyserial.SerialException:
            break

        chunk = await loop.run_in_executor(None, _read_line)
        if chunk:
            buffer += chunk
            while "\n" in buffer:
                line, buffer = buffer.split("\n", 1)
                _process_ascii_line(line.strip(), memory, modbus)

        await asyncio.sleep(0.1)

    ser.close()
    logger.info("[SERIAL] 연결 종료")


# ─────────────────────────────────────────────────────────────────────────────
# 코루틴: 1초마다 RAM 메모리 로그 출력
# ─────────────────────────────────────────────────────────────────────────────
async def memory_log_loop(
    memory: GatewayMemory,
    stop_event: asyncio.Event,
):
    """
    1초마다 RAM에 저장된 Modbus 레지스터 현황을 로그로 출력.

    출력 항목:
      - 관절 각도 J1~J6 (float, 역변환)
      - 레지스터 원본값 (uint16 hex)
      - 상태 비트 (CONNECTED/MOVING)
      - 업데이트 횟수 / 데이터 레이트
    """
    while not stop_event.is_set():
        await asyncio.sleep(LOG_INTERVAL)
        if stop_event.is_set():
            break

        snap = memory.get_snapshot()

        if snap.get("status") == "no data yet":
            logger.info("[MEM] 아직 데이터 없음...")
            continue

        joints = snap.get("joints", {})
        status = snap.get("status", {})
        block  = memory.latest_block

        # 관절 각도 문자열
        joint_str = "  ".join(
            f"J{i+1}={joints.get(f'j{i+1}', 0):+7.2f}°"
            for i in range(6)
        )

        # 레지스터 원본값 (uint16 hex) - 처음 6개 (J1~J6)
        if block:
            raw_str = " ".join(f"0x{block.get(i):04X}" for i in range(6))
        else:
            raw_str = "N/A"

        # 상태
        status_str = "|".join(k.upper() for k, v in status.items() if v)

        logger.info(
            f"[MEM] {joint_str} | "
            f"raw=[{raw_str}] | "
            f"status={status_str or 'IDLE'} | "
            f"rate={snap['data_rate_hz']}Hz | "
            f"updates={snap['update_count']} | "
            f"errs={snap['parse_errors']}"
        )


# ─────────────────────────────────────────────────────────────────────────────
# 코루틴: Listen 시간 제어
# ─────────────────────────────────────────────────────────────────────────────
async def duration_watchdog(
    listen_duration: Union[bool, int],
    stop_event: asyncio.Event,
):
    """
    listen_duration 에 따라 종료 시점 제어.
      True  → 무한 대기 (Ctrl+C 전까지)
      int   → n초 후 stop_event 설정
    """
    if listen_duration is True:
        logger.info("[DURATION] LISTEN_DURATION=True → Ctrl+C로만 종료")
        await stop_event.wait()
    else:
        secs = int(listen_duration)
        logger.info(f"[DURATION] {secs}초 후 자동 종료")
        for remaining in range(secs, 0, -1):
            if stop_event.is_set():
                return
            if remaining <= 5 or remaining % 10 == 0:
                logger.info(f"[DURATION] 종료까지 {remaining}초 남음...")
            await asyncio.sleep(1)
        logger.info(f"[DURATION] {secs}초 경과 → 종료")
        stop_event.set()


# ─────────────────────────────────────────────────────────────────────────────
# 메인
# ─────────────────────────────────────────────────────────────────────────────
async def run_gateway(
    listen_duration: Union[bool, int] = True,
    serial_port: str | None = None,
):
    """
    게이트웨이 메인 루프.

    Args:
        listen_duration: True = 무한, int = n초
        serial_port:     None = 시뮬레이션, "COM3" 등 = 실제 시리얼
    """
    mode = f"시리얼({serial_port})" if serial_port else "시뮬레이션"
    dur  = "무한" if listen_duration is True else f"{listen_duration}초"

    logger.info("=" * 60)
    logger.info("  Mirobot Edge Gateway")
    logger.info(f"  모드: {mode}")
    logger.info(f"  Listen: {dur} | Modbus: {MODBUS_HOST}:{MODBUS_PORT}")
    logger.info("=" * 60)

    # RAM 저장소 초기화
    memory  = GatewayMemory()
    modbus  = ModbusTCPServer(host=MODBUS_HOST, port=MODBUS_PORT)
    stop_ev = asyncio.Event()

    tasks = []
    try:
        # 1. Modbus TCP 서버 시작 (백그라운드)
        modbus_task = asyncio.create_task(modbus.start(), name="modbus-server")
        tasks.append(modbus_task)
        await asyncio.sleep(0.3)  # 서버 기동 대기
        logger.info(f"[MODBUS] port {MODBUS_PORT} Listen 시작 OK")

        # 2. 데이터 수신 루프 (시리얼 or 시뮬레이션)
        if serial_port:
            data_task = asyncio.create_task(
                serial_loop(serial_port, memory, modbus, stop_ev),
                name="serial-loop"
            )
        else:
            data_task = asyncio.create_task(
                simulation_loop(memory, modbus, stop_ev),
                name="sim-loop"
            )
        tasks.append(data_task)

        # 3. 1초마다 메모리 로그
        log_task = asyncio.create_task(
            memory_log_loop(memory, stop_ev),
            name="memory-log"
        )
        tasks.append(log_task)

        # 4. 시간 제한 감시자
        watch_task = asyncio.create_task(
            duration_watchdog(listen_duration, stop_ev),
            name="duration-watchdog"
        )
        tasks.append(watch_task)

        logger.info("")
        logger.info(f"  Edge 클라이언트 연결: python demo_modbus_client.py")
        logger.info(f"  종료: Ctrl+C")
        logger.info("")

        # stop_event 대기
        await stop_ev.wait()

    except KeyboardInterrupt:
        logger.info("\n[GATEWAY] Ctrl+C 감지 → 종료 중...")
        stop_ev.set()
    finally:
        logger.info("[GATEWAY] 태스크 정리 중...")
        for task in tasks:
            if not task.done():
                task.cancel()
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass

        snap = memory.get_snapshot()
        logger.info("=" * 60)
        logger.info("  [GATEWAY] 최종 메모리 상태")
        if snap.get("status") != "no data yet":
            joints = snap.get("joints", {})
            logger.info(f"  총 업데이트: {snap['update_count']}회 ({snap['data_rate_hz']}Hz)")
            logger.info(f"  파싱 오류: {snap['parse_errors']}회")
            j_str = ", ".join(f"J{i+1}={joints.get(f'j{i+1}',0):+.2f}" for i in range(6))
            logger.info(f"  마지막 관절: {j_str}")
        logger.info("=" * 60)


# ─────────────────────────────────────────────────────────────────────────────
# 진입점
# ─────────────────────────────────────────────────────────────────────────────
def _parse_duration(value: str) -> Union[bool, int]:
    """'true'/'True' → True, 숫자 문자열 → int."""
    if value.lower() in ("true", "inf", "forever"):
        return True
    try:
        return int(value)
    except ValueError:
        raise argparse.ArgumentTypeError(f"잘못된 duration 값: '{value}' (true 또는 정수 입력)")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description="Mirobot Edge Gateway",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
예시:
  python gateway.py                      # 시뮬레이션, 무한 실행
  python gateway.py --duration 30        # 시뮬레이션, 30초 실행
  python gateway.py --serial COM3        # 실제 Mirobot, 무한 실행
  python gateway.py --serial COM3 --duration 60
        """,
    )
    parser.add_argument(
        "--duration", "-d",
        type=_parse_duration,
        default=True,
        metavar="SECONDS|true",
        help="Listen 지속 시간: true=무한, 숫자=초 (기본: true)",
    )
    parser.add_argument(
        "--serial", "-s",
        type=str,
        default=None,
        metavar="PORT",
        help="시리얼 포트 (예: COM3). 미지정 시 시뮬레이션 모드",
    )
    parser.add_argument(
        "--simulate",
        action="store_true",
        help="강제 시뮬레이션 모드 (--serial 무시)",
    )
    args = parser.parse_args()

    serial_port = None if args.simulate else args.serial

    # Windows asyncio 정책
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

    try:
        asyncio.run(run_gateway(
            listen_duration=args.duration,
            serial_port=serial_port,
        ))
    except KeyboardInterrupt:
        pass
