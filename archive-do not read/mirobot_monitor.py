"""
Mirobot Modbus 클라이언트
- 게이트웨이에서 데이터 읽기
- 실시간 모니터링

mirobot_gateway.py가 실행 중일 때 사용
"""

from pymodbus.client import ModbusTcpClient
import time
import os

# ============ 설정 ============
SERVER_IP = "192.168.200.23"  # 게이트웨이 IP (같은 PC면 127.0.0.1)
SERVER_PORT = 5002
# ==============================


def clear_screen():
    os.system('cls' if os.name == 'nt' else 'clear')


def main():
    client = ModbusTcpClient(SERVER_IP, port=SERVER_PORT)
    
    if not client.connect():
        print(f"연결 실패: {SERVER_IP}:{SERVER_PORT}")
        print("mirobot_gateway.py가 실행 중인지 확인하세요.")
        return
    
    print(f"연결 성공: {SERVER_IP}:{SERVER_PORT}")
    print("Ctrl+C로 종료\n")
    
    state_names = {0: "Unknown", 1: "Idle", 2: "Run", 3: "Alarm"}
    
    try:
        while True:
            clear_screen()
            
            print("╔══════════════════════════════════════════════════════╗")
            print("║         Mirobot 실시간 모니터 (Modbus TCP)           ║")
            print("╠══════════════════════════════════════════════════════╣")
            
            # 각도 읽기 (주소 0~6)
            angles_result = client.read_holding_registers(address=0, count=7)
            
            # 좌표 읽기 (주소 10~15)
            coords_result = client.read_holding_registers(address=10, count=6)
            
            # 상태 읽기 (주소 20~23)
            status_result = client.read_holding_registers(address=20, count=4)
            
            if not angles_result.isError():
                angles = [v / 100.0 for v in angles_result.registers]
                print(f"║  각도 (도)                                           ║")
                print(f"║    A1: {angles[0]:>8.2f}    A2: {angles[1]:>8.2f}    A3: {angles[2]:>8.2f}  ║")
                print(f"║    A4: {angles[3]:>8.2f}    A5: {angles[4]:>8.2f}    A6: {angles[5]:>8.2f}  ║")
            
            print("╠══════════════════════════════════════════════════════╣")
            
            if not coords_result.isError():
                coords = [v / 100.0 for v in coords_result.registers]
                print(f"║  좌표 (mm/도)                                        ║")
                print(f"║    X: {coords[0]:>8.2f}     Y: {coords[1]:>8.2f}     Z: {coords[2]:>8.2f}  ║")
                print(f"║   RX: {coords[3]:>8.2f}    RY: {coords[4]:>8.2f}    RZ: {coords[5]:>8.2f}  ║")
            
            print("╠══════════════════════════════════════════════════════╣")
            
            if not status_result.isError():
                state_code = status_result.registers[0]
                state_name = state_names.get(state_code, "Unknown")
                pump = status_result.registers[1]
                valve = status_result.registers[2]
                mode = status_result.registers[3]
                
                print(f"║  상태: {state_name:<10}  펌프: {pump:<3}  밸브: {valve:<3}  모드: {mode:<3} ║")
            
            print("╠══════════════════════════════════════════════════════╣")
            print("║  Ctrl+C 종료                                         ║")
            print("╚══════════════════════════════════════════════════════╝")
            
            time.sleep(0.5)
            
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        client.close()


if __name__ == "__main__":
    main()
