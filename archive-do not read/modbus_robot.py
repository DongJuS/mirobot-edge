"""
Mirobot 직접 시리얼 통신 테스트
Studio 완전히 종료 후 실행!
"""

import serial
import time

# COM 포트 확인 (Studio에서 사용하던 포트)
PORT = "COM6"  # 맞는 포트로 변경
BAUD = 115200

print("="*50)
print(" Mirobot 직접 시리얼 통신 테스트")
print("="*50)
print(f" 포트: {PORT}")
print(" Studio가 종료되어 있어야 합니다!")
print("="*50)

try:
    # 시리얼 연결
    ser = serial.Serial(PORT, BAUD, timeout=2)
    print(f"\n[✓] 시리얼 연결 성공")
    time.sleep(2)  # 연결 안정화 대기
    
    # 버퍼 비우기
    ser.reset_input_buffer()
    
    # 상태 조회 명령 전송
    print("\n[1] 상태 조회 (?)")
    ser.write(b"?\r\n")
    time.sleep(0.5)
    response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
    print(f"    응답: {response}")
    
    # 버전 조회
    print("\n[2] 버전 조회")
    ser.write(b"$V\r\n")
    time.sleep(0.5)
    response = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
    print(f"    응답: {response}")
    
    # 홈 명령 (주의: 로봇이 움직입니다!)
    # print("\n[3] 홈 명령")
    # ser.write(b"$H\r\n")
    
    ser.close()
    print("\n[✓] 테스트 완료")
    
except serial.SerialException as e:
    print(f"\n[✗] 시리얼 연결 실패: {e}")
    print("    - Studio가 실행 중이면 종료하세요")
    print("    - COM 포트 번호를 확인하세요")

except Exception as e:
    print(f"\n[✗] 에러: {e}")