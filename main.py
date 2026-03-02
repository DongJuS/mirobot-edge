"""
main.py
-------
Mirobot Edge Gateway - 메인 진입점 및 오케스트레이터.

실행:
  python main.py

환경 변수 (.env 파일):
  MIROBOT_PORT=COM3
  MODBUS_PORT=5002
  LLM_PROVIDER=anthropic
  ANTHROPIC_API_KEY=sk-ant-...

아키텍처:
  ┌─────────────────────────────────────────────────────────┐
  │  asyncio Event Loop                                      │
  │                                                         │
  │  Task 1: Mirobot Interface (polling loop)               │
  │          └──→ raw_data_queue                            │
  │                                                         │
  │  Task 2: Data Processing Pipeline                       │
  │          raw_data_queue → parse → convert               │
  │          └──→ SharedState + Modbus update               │
  │                                                         │
  │  Task 3: Modbus TCP Server (background)                 │
  │          Port 5002, Edge polling target                 │
  │                                                         │
  │  Task 4: Command Dispatch Pipeline                      │
  │          command_queue → Mirobot G-code                 │
  │                                                         │
  │  Task 5: LLM HTTP Server (optional)                     │
  │          POST /command → LLM → command_queue            │
  │                                                         │
  │  Task 6: Console Monitor (diagnostics)                  │
  └─────────────────────────────────────────────────────────┘
"""

import asyncio
import logging
import os
import sys
import signal
import time
from pathlib import Path

# .env 로드
try:
    from dotenv import load_dotenv
    load_dotenv()
except ImportError:
    pass  # dotenv 없어도 환경변수 직접 설정으로 동작

# Rich 로깅 (선택적)
try:
    from rich.logging import RichHandler
    from rich.console import Console
    from rich import print as rprint
    _rich_available = True
    console = Console()
    logging.basicConfig(
        level=os.getenv("LOG_LEVEL", "INFO"),
        format="%(message)s",
        handlers=[RichHandler(console=console, rich_tracebacks=True)],
    )
except ImportError:
    _rich_available = False
    logging.basicConfig(
        level=os.getenv("LOG_LEVEL", "INFO"),
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    )

logger = logging.getLogger("mirobot_gateway.main")


# ────────────────────────────────────────────────
# 설정 로드
# ────────────────────────────────────────────────

class GatewayConfig:
    """환경 변수 기반 설정."""
    # Mirobot
    MIROBOT_PORT            = os.getenv("MIROBOT_PORT", "COM3")
    MIROBOT_BAUDRATE        = int(os.getenv("MIROBOT_BAUDRATE", "115200"))
    MIROBOT_WIFI_HOST       = os.getenv("MIROBOT_WIFI_HOST", "192.168.1.100")
    MIROBOT_WIFI_PORT       = int(os.getenv("MIROBOT_WIFI_PORT", "10000"))
    MIROBOT_CONNECTION_TYPE = os.getenv("MIROBOT_CONNECTION_TYPE", "serial")
    POLLING_INTERVAL        = float(os.getenv("POLLING_INTERVAL_MS", "100")) / 1000.0

    # Modbus
    MODBUS_HOST    = os.getenv("MODBUS_HOST", "0.0.0.0")
    MODBUS_PORT    = int(os.getenv("MODBUS_PORT", "5002"))
    MODBUS_UNIT_ID = int(os.getenv("MODBUS_UNIT_ID", "1"))

    # LLM
    LLM_PROVIDER        = os.getenv("LLM_PROVIDER", "anthropic")
    ANTHROPIC_API_KEY   = os.getenv("ANTHROPIC_API_KEY", "")
    OPENAI_API_KEY      = os.getenv("OPENAI_API_KEY", "")
    LLM_MODEL_ANTHROPIC = os.getenv("LLM_MODEL_ANTHROPIC", "claude-opus-4-6")
    LLM_MODEL_OPENAI    = os.getenv("LLM_MODEL_OPENAI", "gpt-4o")

    # HTTP API (LLM 명령 수신 서버)
    HTTP_HOST = os.getenv("HTTP_HOST", "127.0.0.1")
    HTTP_PORT = int(os.getenv("HTTP_PORT", "8080"))

    @classmethod
    def validate(cls) -> list[str]:
        """설정 유효성 검사. 경고 메시지 리스트 반환."""
        warnings = []
        if cls.LLM_PROVIDER == "anthropic" and not cls.ANTHROPIC_API_KEY:
            warnings.append("ANTHROPIC_API_KEY not set - LLM features disabled")
        if cls.LLM_PROVIDER == "openai" and not cls.OPENAI_API_KEY:
            warnings.append("OPENAI_API_KEY not set - LLM features disabled")
        return warnings


# ────────────────────────────────────────────────
# 컴포넌트 임포트 (지연 임포트로 오류 격리)
# ────────────────────────────────────────────────

def import_components():
    """모든 컴포넌트 임포트. 오류 시 상세 안내."""
    try:
        from mirobot_gateway.mirobot_interface import (
            MirobotSerialInterface, MirobotWiFiInterface,
            MirobotRawData, MirobotParser,
        )
        from mirobot_gateway.modbus_server import ModbusTCPServer
        from mirobot_gateway.llm_controller import LLMController, LLMStatus
        from mirobot_gateway.state_manager import (
            SharedStateManager,
            data_processing_pipeline,
            command_dispatch_pipeline,
        )
        return (
            MirobotSerialInterface, MirobotWiFiInterface,
            MirobotRawData, MirobotParser,
            ModbusTCPServer, LLMController, LLMStatus,
            SharedStateManager, data_processing_pipeline, command_dispatch_pipeline,
        )
    except ImportError as e:
        logger.error(f"Import error: {e}")
        logger.error("Run: pip install -r requirements.txt")
        sys.exit(1)


# ────────────────────────────────────────────────
# 선택적 HTTP API 서버 (LLM 명령 수신)
# ────────────────────────────────────────────────

async def create_http_api_server(state, llm_controller, config: GatewayConfig):
    """
    간단한 HTTP API 서버 (aiohttp 기반).
    LLM 텍스트 명령 수신용 엔드포인트 제공.

    POST http://localhost:8080/command
    Body: {"text": "오른쪽으로 90도 회전해"}
    """
    try:
        from aiohttp import web

        async def handle_command(request):
            try:
                body = await request.json()
                text = body.get("text", "").strip()
                if not text:
                    return web.json_response({"error": "text is required"}, status=400)

                logger.info(f"HTTP API command received: '{text}'")

                # LLM 처리
                from mirobot_gateway.data_converter import LLMStatus
                await state.set_llm_status(LLMStatus.PROCESSING)
                response = await llm_controller.process_command(
                    text,
                    current_joints=state.get_current_joints(),
                )

                if response.command:
                    await state.command_queue.put(response.command)
                    return web.json_response({
                        "status": "queued",
                        "command": {
                            "j1": response.command.j1,
                            "j2": response.command.j2,
                            "j3": response.command.j3,
                            "j4": response.command.j4,
                            "j5": response.command.j5,
                            "j6": response.command.j6,
                            "speed": response.command.speed,
                            "reasoning": response.command.reasoning,
                        },
                        "latency_ms": round(response.latency_ms, 1),
                    })
                else:
                    return web.json_response({
                        "status": "error",
                        "error": response.error,
                    }, status=422)

            except Exception as e:
                logger.error(f"HTTP API error: {e}", exc_info=True)
                return web.json_response({"error": str(e)}, status=500)

        async def handle_status(request):
            """현재 시스템 상태 반환."""
            return web.json_response(state.get_diagnostics())

        async def handle_health(request):
            return web.json_response({"status": "ok", "timestamp": time.time()})

        app = web.Application()
        app.router.add_post("/command", handle_command)
        app.router.add_get("/status", handle_status)
        app.router.add_get("/health", handle_health)

        runner = web.AppRunner(app)
        await runner.setup()
        site = web.TCPSite(runner, config.HTTP_HOST, config.HTTP_PORT)
        await site.start()

        logger.info(f"HTTP API server started: http://{config.HTTP_HOST}:{config.HTTP_PORT}")
        logger.info(f"  POST /command  - Send LLM text command")
        logger.info(f"  GET  /status   - System diagnostics")
        logger.info(f"  GET  /health   - Health check")

        return runner

    except ImportError:
        logger.warning("aiohttp not installed - HTTP API server disabled")
        return None


# ────────────────────────────────────────────────
# 콘솔 모니터 (터미널 상태 표시)
# ────────────────────────────────────────────────

async def console_monitor(state, interval: float = 5.0):
    """주기적으로 시스템 상태를 콘솔에 출력."""
    while True:
        await asyncio.sleep(interval)
        diag = state.get_diagnostics()

        joints = diag.get("last_joint_data", {})
        joint_str = "  ".join(
            f"J{i+1}={joints.get(f'j{i+1}', 0):.1f}°"
            for i in range(6)
        ) if joints else "N/A"

        logger.info(
            f"[MONITOR] Uptime={diag['uptime_sec']}s | "
            f"Rate={diag['data_rate_hz']}Hz | "
            f"LLM={diag['llm_status']} | "
            f"Joints=[{joint_str}]"
        )


# ────────────────────────────────────────────────
# 메인 오케스트레이터
# ────────────────────────────────────────────────

async def main():
    """
    비동기 메인 함수. 모든 컴포넌트를 초기화하고 태스크를 시작합니다.
    """
    config = GatewayConfig()

    logger.info("=" * 60)
    logger.info("  Mirobot Edge Gateway v1.0.0")
    logger.info("=" * 60)

    # 설정 검증
    warnings = config.validate()
    for w in warnings:
        logger.warning(f"CONFIG WARNING: {w}")

    # 컴포넌트 임포트
    (
        MirobotSerialInterface, MirobotWiFiInterface,
        MirobotRawData, MirobotParser,
        ModbusTCPServer, LLMController, LLMStatus,
        SharedStateManager, data_processing_pipeline, command_dispatch_pipeline,
    ) = import_components()

    # ── 1. 공유 상태 초기화
    state = SharedStateManager()
    logger.info("Shared state manager initialized")

    # ── 2. Mirobot 인터페이스 초기화
    async def on_raw_data(raw_data):
        """Mirobot에서 데이터 수신 시 큐에 넣기."""
        try:
            state.raw_data_queue.put_nowait(raw_data)
        except asyncio.QueueFull:
            logger.warning("Raw data queue full - dropping data")

    if config.MIROBOT_CONNECTION_TYPE == "wifi":
        mirobot = MirobotWiFiInterface(
            host=config.MIROBOT_WIFI_HOST,
            port=config.MIROBOT_WIFI_PORT,
            polling_interval=config.POLLING_INTERVAL,
            on_data=on_raw_data,
        )
        logger.info(f"Mirobot WiFi interface: {config.MIROBOT_WIFI_HOST}:{config.MIROBOT_WIFI_PORT}")
    else:
        mirobot = MirobotSerialInterface(
            port=config.MIROBOT_PORT,
            baudrate=config.MIROBOT_BAUDRATE,
            polling_interval=config.POLLING_INTERVAL,
            on_data=on_raw_data,
        )
        logger.info(f"Mirobot Serial interface: {config.MIROBOT_PORT} @ {config.MIROBOT_BAUDRATE}bps")

    # ── 3. Modbus TCP 서버 초기화
    modbus_server = ModbusTCPServer(
        host=config.MODBUS_HOST,
        port=config.MODBUS_PORT,
        unit_id=config.MODBUS_UNIT_ID,
    )
    await state.set_modbus_running(False)
    logger.info(f"Modbus TCP Server: {config.MODBUS_HOST}:{config.MODBUS_PORT}")

    # ── 4. LLM 컨트롤러 초기화
    api_key = (
        config.ANTHROPIC_API_KEY
        if config.LLM_PROVIDER == "anthropic"
        else config.OPENAI_API_KEY
    )
    model = (
        config.LLM_MODEL_ANTHROPIC
        if config.LLM_PROVIDER == "anthropic"
        else config.LLM_MODEL_OPENAI
    )

    async def on_llm_command(command):
        """LLM이 명령 생성 시 command_queue에 넣기."""
        await state.command_queue.put(command)
        await state.set_llm_status(LLMStatus.PROCESSING, command)

    llm_controller = LLMController(
        provider=config.LLM_PROVIDER,
        api_key=api_key,
        model=model,
        on_command=on_llm_command,
    )

    if api_key:
        state.status.llm_ready = True
        logger.info(f"LLM Controller: {config.LLM_PROVIDER} ({model})")
    else:
        logger.warning("LLM Controller: API key not set, text commands disabled")

    # ── 5. Graceful shutdown 핸들러
    shutdown_event = asyncio.Event()

    def _shutdown_handler():
        logger.info("Shutdown signal received...")
        shutdown_event.set()

    loop = asyncio.get_event_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, _shutdown_handler)
        except NotImplementedError:
            # Windows에서 일부 시그널 미지원
            pass

    # ── 6. 모든 비동기 태스크 시작
    logger.info("Starting all async tasks...")

    tasks = []
    try:
        # Task 1: Modbus TCP 서버 (백그라운드)
        modbus_task = asyncio.create_task(
            modbus_server.start(),
            name="modbus_server",
        )
        tasks.append(modbus_task)
        await asyncio.sleep(0.2)  # 서버 바인딩 대기
        await state.set_modbus_running(True)

        # Task 2: Mirobot 폴링 루프
        mirobot_task = asyncio.create_task(
            mirobot.run_polling_loop(),
            name="mirobot_polling",
        )
        tasks.append(mirobot_task)

        # Task 3: 데이터 처리 파이프라인
        pipeline_task = asyncio.create_task(
            data_processing_pipeline(state, modbus_server),
            name="data_pipeline",
        )
        tasks.append(pipeline_task)

        # Task 4: 명령 디스패치 파이프라인
        dispatch_task = asyncio.create_task(
            command_dispatch_pipeline(state, mirobot),
            name="cmd_dispatch",
        )
        tasks.append(dispatch_task)

        # Task 5: HTTP API 서버 (선택적)
        http_runner = await create_http_api_server(state, llm_controller, config)

        # Task 6: 콘솔 모니터
        monitor_task = asyncio.create_task(
            console_monitor(state, interval=10.0),
            name="console_monitor",
        )
        tasks.append(monitor_task)

        logger.info("")
        logger.info("=" * 60)
        logger.info("  Mirobot Edge Gateway RUNNING")
        logger.info(f"  Mirobot: {config.MIROBOT_PORT} ({config.MIROBOT_CONNECTION_TYPE})")
        logger.info(f"  Modbus:  Port {config.MODBUS_PORT} (Holding Registers 40001~40030)")
        logger.info(f"  HTTP:    http://localhost:{config.HTTP_PORT}/command")
        logger.info(f"  LLM:     {config.LLM_PROVIDER} ({model})")
        logger.info("  Press Ctrl+C to stop")
        logger.info("=" * 60)
        logger.info("")

        # 종료 대기
        await shutdown_event.wait()

    except asyncio.CancelledError:
        pass
    except Exception as e:
        logger.error(f"Fatal error: {e}", exc_info=True)
    finally:
        logger.info("Shutting down...")

        # 모든 태스크 취소
        for task in tasks:
            if not task.done():
                task.cancel()
                try:
                    await task
                except (asyncio.CancelledError, Exception):
                    pass

        # Mirobot 연결 해제
        if hasattr(mirobot, 'disconnect'):
            mirobot.disconnect()

        # HTTP 서버 정리
        if http_runner:
            await http_runner.cleanup()

        logger.info("Mirobot Edge Gateway stopped")


if __name__ == "__main__":
    # Windows asyncio 이벤트 루프 정책 설정
    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
