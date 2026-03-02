"""
demo_modbus_client.py
---------------------
Edge 서버 역할의 Modbus TCP 클라이언트 데모.

이 스크립트를 실행하면 게이트웨이(포트 5002)에서
로봇 상태를 실시간으로 폴링하여 출력합니다.

실행: python demo_modbus_client.py [gateway_ip]
"""

import asyncio
import sys
import time

try:
    from pymodbus.client import AsyncModbusTcpClient
except ImportError:
    print("ERROR: pymodbus not installed. Run: pip install pymodbus")
    sys.exit(1)


# Modbus 레지스터 맵 (data_converter.py 와 동일)
REG_MAP = {
    "J1": (0, 100),   # (address, scale)
    "J2": (1, 100),
    "J3": (2, 100),
    "J4": (3, 100),
    "J5": (4, 100),
    "J6": (5, 100),
    "EE_X":    (6, 10),
    "EE_Y":    (7, 10),
    "EE_Z":    (8, 10),
    "EE_Roll": (9, 100),
    "EE_Pitch":(10, 100),
    "EE_Yaw":  (11, 100),
    "Gripper": (12, 10),
    "PumpPWM": (17, 1),
    "ValvePWM": (18, 1),
}


def decode_int16(raw_uint16: int) -> int:
    """uint16 → int16 (2의 보수 역변환)."""
    return raw_uint16 - 65536 if raw_uint16 > 32767 else raw_uint16


def decode_status(flags: int) -> str:
    """상태 플래그 → 텍스트 변환."""
    parts = []
    if flags & 0x01: parts.append("CONNECTED")
    if flags & 0x02: parts.append("MOVING")
    if flags & 0x04: parts.append("ERROR")
    if flags & 0x08: parts.append("LLM_ACTIVE")
    return "|".join(parts) if parts else "IDLE"


async def poll_robot_data(gateway_ip: str = "127.0.0.1", gateway_port: int = 5002):
    """
    Mirobot Edge Gateway에서 로봇 상태를 실시간 폴링.
    100ms 간격으로 30개 Holding Register 읽기.
    """
    print(f"\nConnecting to Mirobot Edge Gateway at {gateway_ip}:{gateway_port}...")

    poll_count = 0
    error_count = 0

    async with AsyncModbusTcpClient(gateway_ip, port=gateway_port) as client:
        if not client.connected:
            print(f"ERROR: Cannot connect to {gateway_ip}:{gateway_port}")
            print("Make sure the gateway is running: python main.py")
            return

        print(f"Connected! Polling robot data (Ctrl+C to stop)\n")
        print("-" * 70)

        while True:
            try:
                t0 = time.time()

                # Holding Register 읽기 (address=0, count=30, unit=1)
                result = await client.read_holding_registers(
                    address=0,
                    count=30,
                    slave=1,
                )
                latency_ms = (time.time() - t0) * 1000
                poll_count += 1

                if result.isError():
                    error_count += 1
                    print(f"[{poll_count}] Modbus error: {result}")
                    await asyncio.sleep(0.5)
                    continue

                regs = result.registers

                # 관절 각도 디코딩
                joints = {
                    name: decode_int16(regs[addr]) / scale
                    for name, (addr, scale) in REG_MAP.items()
                    if name.startswith("J") and not name.startswith("J_")
                    and len(name) == 2
                }

                # 엔드이펙터 디코딩
                ee = {
                    "X":     decode_int16(regs[6])  / 10.0,
                    "Y":     decode_int16(regs[7])  / 10.0,
                    "Z":     decode_int16(regs[8])  / 10.0,
                    "Roll":  decode_int16(regs[9])  / 100.0,
                    "Pitch": decode_int16(regs[10]) / 100.0,
                    "Yaw":   decode_int16(regs[11]) / 100.0,
                }
                gripper = decode_int16(regs[12]) / 10.0
                status = regs[13]
                ts_low, ts_high = regs[14], regs[15]
                timestamp = (ts_high << 16) | ts_low
                llm_status = regs[16]
                pump_pwm = regs[17] if len(regs) > 17 else 0
                valve_pwm = regs[18] if len(regs) > 18 else 0

                # 출력
                if poll_count % 10 == 1:  # 10번마다 헤더
                    print(f"\n{'Poll#':>6}  {'J1':>7} {'J2':>7} {'J3':>7} "
                          f"{'J4':>7} {'J5':>7} {'J6':>7}  "
                          f"{'Grip':>5} {'Pmp':>4} {'Vlv':>4}  {'Status':<20}  {'Lat':>6}")
                    print("-" * 102)

                joint_str = "  ".join(f"{decode_int16(regs[i])/100.0:+6.1f}°" for i in range(6))
                llm_map = {0: "IDLE", 1: "PROC", 2: "DONE", 3: "ERR"}

                print(
                    f"{poll_count:>6}  {joint_str}  "
                    f"{gripper:>4.1f}  "
                    f"{pump_pwm:>4d} {valve_pwm:>4d}  "
                    f"{decode_status(status):<20}  "
                    f"{latency_ms:>5.1f}ms"
                )

            except KeyboardInterrupt:
                break
            except Exception as e:
                error_count += 1
                print(f"Error: {e}")
                await asyncio.sleep(1.0)
                continue

            await asyncio.sleep(0.1)  # 100ms 폴링

    print(f"\nPolling stopped. Total: {poll_count} polls, {error_count} errors")


async def send_llm_command(text: str, gateway_ip: str = "127.0.0.1"):
    """HTTP API를 통해 LLM 텍스트 명령 전송."""
    try:
        import aiohttp
    except ImportError:
        print("aiohttp not installed. Run: pip install aiohttp")
        return

    async with aiohttp.ClientSession() as session:
        async with session.post(
            f"http://{gateway_ip}:8080/command",
            json={"text": text},
        ) as resp:
            result = await resp.json()
            print(f"\nLLM Command Result:")
            import json
            print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Mirobot Edge Gateway - Modbus Client Demo")
    parser.add_argument("--host", default="127.0.0.1", help="Gateway IP address")
    parser.add_argument("--port", type=int, default=5002, help="Modbus TCP port")
    parser.add_argument("--command", type=str, help="Send LLM text command")
    args = parser.parse_args()

    if sys.platform == "win32":
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())

    if args.command:
        asyncio.run(send_llm_command(args.command, args.host))
    else:
        asyncio.run(poll_robot_data(args.host, args.port))
