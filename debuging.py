"""
응답 형식 확인용 디버그
"""

import serial
import time

ser = serial.Serial("COM6", 115200, timeout=2)
time.sleep(2)
ser.reset_input_buffer()

# 상태 조회
ser.write(b"?\r\n")
time.sleep(0.5)

# 원본 응답 확인
raw = ser.read(ser.in_waiting)
print("=== 원본 (bytes) ===")
print(raw)
print("\n=== 디코딩 ===")
print(raw.decode('utf-8', errors='ignore'))

ser.close()