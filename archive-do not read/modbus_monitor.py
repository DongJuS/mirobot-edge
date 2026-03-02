"""
Modbus TCP 실시간 모니터링 클라이언트
서버와 별도로 실행하여 데이터 확인
"""

from pymodbus.client import ModbusTcpClient
import time
import os
from datetime import datetime

# ============ 설정 ============
SERVER_IP = "192.168.200.23"  # 서버 IP
SERVER_PORT = 5002
REFRESH_RATE = 0.5  # 초
# ==============================


def clear_screen():
    os.system('cls' if os.name == 'nt' else 'clear')


def main():
    client = ModbusTcpClient(SERVER_IP, port=SERVER_PORT)
    
    if not client.connect():
        print(f"연결 실패: {SERVER_IP}:{SERVER_PORT}")
        return
    
    print(f"연결 성공: {SERVER_IP}:{SERVER_PORT}")
    print("Ctrl+C로 종료\n")
    
    axis_names = ['A', 'B', 'C', 'D', 'X', 'Y', 'Z']
    
    try:
        while True:
            clear_screen()
            
            print("="*50)
            print(" Mirobot 실시간 모니터 (Modbus TCP)")
            print("="*50)
            print(f" 서버: {SERVER_IP}:{SERVER_PORT}")
            print(f" 시간: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
            print("="*50)
            
            # Holding Register 읽기
            result = client.read_holding_registers(address=0, count=7)
            
            if result.isError():
                print("\n ⚠️  데이터 읽기 실패")
            else:
                print("\n 축   │ 레지스터 │  각도(°)")
                print("─────┼─────────┼──────────")
                
                for i, (name, val) in enumerate(zip(axis_names, result.registers)):
                    angle = val / 100.0
                    bar = "█" * int(abs(angle) / 5)  # 시각화
                    sign = "+" if angle >= 0 else ""
                    print(f"  {name}  │  {val:>5}  │ {sign}{angle:>6.2f}  {bar}")
                
                print("─────┴─────────┴──────────")
                print(f"\n Raw: {result.registers}")
            
            print("\n [Ctrl+C] 종료")
            time.sleep(REFRESH_RATE)
            
    except KeyboardInterrupt:
        print("\n\n종료")
    finally:
        client.close()


if __name__ == "__main__":
    main()