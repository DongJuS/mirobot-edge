"""
demo_simulate.py
----------------
실제 Mirobot 없이 시스템 전체 동작을 시뮬레이션하는 데모.

Mirobot 대신 사인파 기반 가상 관절 데이터를 생성하여
전체 파이프라인(파싱 → 변환 → Modbus 서버)을 테스트합니다.

실행: python demo_simulate.py

별도 터미널에서 클라이언트 연결:
  python demo_modbus_client.py
"""
import asyncio
import math
import time
import sys
import logging
import os

# .env 로드
try:
    from dotenv import load_dotenv
    load_dotenv()
except ImportError:
    pass

logging.basicConfig(
    level="INFO",
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger("simulate")


def generate_fake_mirobot_line(t: float) -> str:
    """
    시간 t에 따른 가상 Mirobot 응답 생성.
    사인파로 부드러운 관절 움직임 시뮬레이션.
    """
    j1 = 45.0  * math.sin(t * 0.3)
    j2 = 30.0  * math.sin(t * 0.5 + 1.0)
    j3 = 60.0  * math.sin(t * 0.4 + 2.0)
    j4 = 90.0  * math.sin(t * 0.2 + 0.5)
    j5 = 20.0  * math.sin(t * 0.7 + 1.5)
    j6 = 180.0 * math.sin(t * 0.1)
    pump_pwm = int(128 + 127 * math.sin(t * 0.17))
    valve_pwm = int(128 + 127 * math.sin(t * 0.23 + 1.2))

    return (
        f"Angle: A1:{j1:.2f} A2:{j2:.2f} A3:{j3:.2f} "
        f"A4:{j4:.2f} A5:{j5:.2f} A6:{j6:.2f} "
        f"Gripper:{10.0 + 5.0 * math.sin(t * 0.2):.1f} "
        f"Pump PWM:{pump_pwm} Valve PWM:{valve_pwm}"
    )


async def simulate_mirobot_stream(state, interval: float = 0.1):
    """가상 Mirobot 데이터 스트림 생성."""
    from mirobot_gateway.mirobot_interface import MirobotRawData

    logger.info("Simulated Mirobot stream started (sine wave motion)")
    t = 0.0
    count = 0

    while True:
        line = generate_fake_mirobot_line(t)
        raw_data = MirobotRawData(raw_line=line)

        try:
            state.raw_data_queue.put_nowait(raw_data)
        except asyncio.QueueFull:
            pass

        t += interval
        count += 1

        if count % 100 == 0:
            logger.info(f"Simulated {count} data points | {line[:60]}...")

        await asyncio.sleep(interval)


async def main_simulate():
    """시뮬레이션 메인 함수."""
    from mirobot_gateway.modbus_server import ModbusTCPServer
    from mirobot_gateway.state_manager import SharedStateManager, data_processing_pipeline

    logger.info("=" * 60)
    logger.info("  Mirobot Edge Gateway - SIMULATION MODE")
    logger.info("  (No real Mirobot required)")
    logger.info("=" * 60)

    # 상태 관리자
    state = SharedStateManager()
    state.status.mirobot_connected = True

    # Modbus 서버
    modbus_server = ModbusTCPServer(host="0.0.0.0", port=5002)

    shutdown_event = asyncio.Event()

    tasks = []
    try:
        # Modbus 서버 시작
        modbus_task = asyncio.create_task(modbus_server.start(), name="modbus")
        tasks.append(modbus_task)
        await asyncio.sleep(0.3)

        # 데이터 파이프라인 시작
        pipeline_task = asyncio.create_task(
            data_processing_pipeline(state, modbus_server),
            name="pipeline",
        )
        tasks.append(pipeline_task)

        # 시뮬레이션 스트림 시작
        sim_task = asyncio.create_task(
            simulate_mirobot_stream(state, interval=0.1),
            name="simulation",
        )
        tasks.append(sim_task)

        logger.info("")
        logger.info("Simulation running!")
        logger.info("  Modbus TCP: port 5002 (Holding Registers 40001~40030)")
        logger.info("  Connect with: python demo_modbus_client.py")
        logger.info("  Press Ctrl+C to stop")
        logger.info("")

        # 10초마다 상태 출력
        while True:
            await asyncio.sleep(10)
            diag = state.get_diagnostics()
            jd = diag.get("last_joint_data", {})
            if jd:
                joints = "  ".join(
                    f"J{i+1}={jd.get(f'j{i+1}', 0):+6.1f}°"
                    for i in range(6)
                )
                logger.info(f"[SIM] {joints} | Rate={diag['data_rate_hz']}Hz")

    except KeyboardInterrupt:
        pass
    finally:
        logger.info("Stopping simulation...")
        for task in tasks:
            if not task.done():
                task.cancel()
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass
        logger.info("Simulation stopped")


if __name__ == "__main__":
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

    try:
        asyncio.run(main_simulate())
    except KeyboardInterrupt:
        pass
