"""
연결 테스트 스크립트
"""

from pymodbus.client import ModbusTcpClient
import serial.tools.list_ports

print("="*40)
print(" 연결 테스트")
print("="*40)

# 1. COM 포트 확인
print("\n[1] COM 포트 목록:")
for p in serial.tools.list_ports.comports():
    marker = " ◀ Mirobot?" if ('USB' in p.description or 'CH340' in p.description) else ""
    print(f"    {p.device}: {p.description}{marker}")

# 2. Modbus 서버 연결 테스트
print("\n[2] Modbus 서버 연결 테스트:")
SERVER_IP = "192.168.200.23"
SERVER_PORT = 5002

client = ModbusTcpClient(SERVER_IP, port=SERVER_PORT)
if client.connect():
    print(f"    ✅ 연결 성공: {SERVER_IP}:{SERVER_PORT}")
    
    result = client.read_holding_registers(address=0, count=7)
    if not result.isError():
        print(f"    ✅ 데이터 읽기 성공: {result.registers}")
    else:
        print(f"    ❌ 데이터 읽기 실패")
    
    client.close()
else:
    print(f"    ❌ 연결 실패: {SERVER_IP}:{SERVER_PORT}")
    print("       서버가 실행 중인지 확인하세요.")

print("\n" + "="*40)
