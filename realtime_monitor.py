"""
실시간 모니터링 (별도 터미널에서 실행)
"""

from pymodbus.client import ModbusTcpClient
import time
import os

IOA_IP = "192.168.200.23"
IOA_PORT = 5003

def clear():
    os.system('cls' if os.name == 'nt' else 'clear')

def main():
    client = ModbusTcpClient(IOA_IP, port=IOA_PORT)
    
    if not client.connect():
        print("연결 실패!")
        return
    
    axis_names = ['A1', 'A2', 'A3', 'A4', 'A5', 'A6']
    
    try:
        while True:
            clear()
            
            print("╔════════════════════════════════════════════╗")
            print("║     Mirobot 실시간 모니터                  ║")
            print("╠════════════════════════════════════════════╣")
            
            result = client.read_holding_registers(address=0, count=6)
            
            if not result.isError():
                angles = [v / 100.0 for v in result.registers]
                
                for name, angle in zip(axis_names, angles):
                    bar_len = int(abs(angle) / 3)
                    bar = "█" * min(bar_len, 20)
                    sign = "+" if angle >= 0 else "-"
                    print(f"║  {name}: {sign}{abs(angle):>6.2f}°  {bar:<20} ║")
            else:
                print("║  데이터 읽기 실패                          ║")
            
            print("╠════════════════════════════════════════════╣")
            print("║  Ctrl+C 종료                               ║")
            print("╚════════════════════════════════════════════╝")
            
            time.sleep(0.3)
            
    except KeyboardInterrupt:
        print("\n종료")
    finally:
        client.close()

if __name__ == "__main__":
    main()
