# -*- coding: utf-8 -*-
"""
미로봇 AI 비전 세트를 사용할 때 색상 블록을 인식하고 좌표를
로봇팔 좌표계로 변환하여 흡착 후 색상별 위치로 이동하는 예제입니다.

이 스크립트는 WLKATA 미로봇 사용자 매뉴얼의 'Color Sorting Example'
섹션에 공개된 파이썬 코드를 기반으로 합니다【320338931787791†screenshot】.  카메라를
초기화하고 (RGB565, QVGA), 수동 화이트 밸런스와 게인을 끈 후 버튼을
사용하여 로봇팔 끝의 높이(high_z)와 카메라 캘리브레이션 위치(bx, by)를
설정합니다【551061547241271†screenshot】.  이후 색상 블록을 감지하고 픽셀 좌표를
상대 좌표로 변환한 뒤 G‑code 명령을 UART를 통해 로봇팔에 전송합니다【236963911477439†screenshot】.
"""

import sensor
import image
import time
import lcd
import pyb
from pyb import UART, Pin, Timer

# 캘리브레이션 정보를 저장할 파일 경로
value_file = 'dfg.txt'

# 기본 로봇팔 엔드 이펙터 높이(수직축 Z)
high_z = 50

# 블록을 찾기 위한 기본 위치 (픽셀 좌표)
bx = 140
by = 120

# 좌표 오프셋 (필요에 따라 수정)
cx = 0
cy = 0

# 색상 임계값 설정 (RGB565) – 빨간색, 녹색, 파란색 순서【320338931787791†screenshot】
thresholds = [
    (0, 100, 25, 127, -128, 127),  # 빨강
    (0, 100, -128, 11, 127),       # 녹색
    (0, 100, -128, 127, -128, -20) # 파랑
]

# 색상 검출 영역 및 LCD 표시 영역 설정
color_roi = (bx - 75, by - 75, 150, 150)  # 색상 ROI
lcd_roi   = (bx - 65, by - 82, 128, 160)  # LCD ROI

# 로봇팔 동작 완료를 기다리는 함수【236963911477439†screenshot】
def mirobot_wait_finish():
    in_byte = ''
    while '>' not in in_byte:
        while uart.any():
            try:
                # 수신 버퍼에서 한 줄 읽음
                in_byte = uart.readline().decode()
            except Exception:
                # 디코딩 오류는 무시하고 반복
                pass

# 시리얼(UART3) 초기화 (보율 115200)
uart = UART(3, 115200)

# 입력 버튼 (P6 핀, 풀업)
Key = Pin('P6', Pin.IN, Pin.PULL_UP)

# 온보드 LED 및 PWM 초기화 – 밝기 조절에 사용
tim = Timer(4, freq=1000)
Led_pwm = tim.channel(3, Timer.PWM, pin=Pin('P9'), pulse_width_percent=0)

Led_R = pyb.LED(1)  # 빨강 LED
Led_G = pyb.LED(2)  # 녹색 LED
Led_B = pyb.LED(3)  # 파란 LED

# 초기화 과정: 로봇팔 홈 포지션으로 이동 후 좌표계 모드 설정【551061547241271†screenshot】
def initialize_robot():
    # 로봇 컨트롤러가 리턴 모드를 허용하도록 설정
    uart.write(b"$A0 = 1\n")
    uart.write(b"$H\n")  # 원점 복귀
    mirobot_wait_finish()
    pyb.delay(2000)
    # 좌표 모드 설정 및 흡착기 끄기
    uart.write(b"M20 G90 G90 F2000\n")
    uart.write(b"M3S0\n")
    mirobot_wait_finish()

# 카메라 초기화: 화질·색상 포맷 설정 및 자동 보정 해제
def initialize_camera():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)  # 320×240
    sensor.skip_frames(time=2000)
    sensor.set_auto_gain(False)      # 자동 게인 off
    sensor.set_auto_whitebal(False)  # 자동 화이트밸런스 off

def calibrate_camera_and_height():
    """
    전원을 켤 때 버튼이 눌린 상태이면 카메라 위치와 Z 높이를
    캘리브레이션합니다. 빨간 블록을 가운데에 두고 버튼을 짧게
    눌러 높이를 조정한 뒤 길게 눌러 확정합니다【551061547241271†screenshot】.
    """
    global high_z, bx, by

    # 파란 LED 켜서 캘리브레이션 모드 표시
    Led_B.on()

    # 빨간 블록이 화면 중앙에 위치하도록 십자선을 표시하며 버튼이
    # 떨어질 때까지 기다림
    while Key.value():
        img = sensor.snapshot()
        # 기준 십자선 및 사각형 표시
        img.draw_cross(bx, by, color=(0, 0, 0), size=10, thickness=1)
        img.draw_rectangle(bx - 50, by - 50, 100, 100, color=(0, 0, 0))
        lcd.display(img, roi=lcd_roi)
        # 로봇팔을 현재 높이로 이동
        uart.write(('X210Y0Z' + str(high_z) + '\n').encode())
        mirobot_wait_finish()

    # 버튼을 놓으면 십자선 중앙에 블록을 놓고 Z 높이를 조정
    keytime = 0
    while True:
        img = sensor.snapshot()
        lcd.display(img, roi=lcd_roi)
        while Key.value() == 0:
            keytime += 1
            pyb.delay(1)
        if 0 < keytime < 2000:
            # 짧은 눌림: 높이 감소
            high_z -= 1
            uart.write(('Z' + str(high_z) + '\n').encode())
            if high_z < -10:
                break
        elif keytime >= 2000:
            # 길게 눌림: 현재 빨간 블록의 중심을 찾아 bx, by 저장
            uart.write(b"X150Y-150Z120\n")  # 흡착기를 좌표에서 분리
            mirobot_wait_finish()
            # 빨간 블록 위치 탐색
            while True:
                img = sensor.snapshot()
                for blob in img.find_blobs(thresholds, x_stride=10, y_stride=10):
                    # 코드 1은 빨간 블록
                    if blob.code() == 1:
                        img.draw_cross(blob.cx(), blob.cy())
                        img.draw_rectangle(blob.rect())
                        bx = blob.cx()
                        by = blob.cy()
                        lcd.display(img, roi=lcd_roi)
                        # 캘리브레이션 결과 저장
                        with open(value_file, 'w') as f:
                            f.write(str(high_z) + '\n')
                            f.write(str(bx) + '\n')
                            f.write(str(by) + '\n')
                        return
                lcd.display(img, roi=lcd_roi)
                pyb.delay(100)
        keytime = 0


def read_or_init_calibration():
    """캘리브레이션 파일을 읽거나 존재하지 않으면 초기값을 기록합니다【528191638228458†screenshot】."""
    global high_z, bx, by
    try:
        with open(value_file, 'r') as f:
            high_z = int(f.readline())
            bx = int(f.readline())
            by = int(f.readline())
    except Exception:
        with open(value_file, 'w') as f:
            f.write(str(high_z) + '\n')
            f.write(str(bx) + '\n')
            f.write(str(by) + '\n')

def main():
    # LCD 초기화
    lcd.init()
    Led_R.off()

    initialize_robot()
    initialize_camera()

    # 전원을 켤 때 버튼이 눌려 있으면 캘리브레이션 모드로 진입
    if Key.value() == 0:
        calibrate_camera_and_height()

    # 파일에서 캘리브레이션 값 읽기 또는 기본값 기록
    read_or_init_calibration()

    # 정상 동작 시 녹색 LED 켬
    Led_G.on()

    # 무한 루프: 색상 블록을 감지하고 흡착 후 색상별 위치로 이동【366844692684196†screenshot】
    while True:
        img = sensor.snapshot()
        # 캘리브레이션 기준 십자선과 사각형을 표시
        img.draw_cross(bx, by, color=(0, 0, 0), size=10, thickness=1)
        img.draw_rectangle(bx - 50, by - 50, 100, 100, color=(0, 0, 0))

        # ROI 범위에서 색상 블록 탐색
        for blob in img.find_blobs(thresholds, roi=color_roi, x_stride=10, y_stride=10):
            color_code = blob.code()
            color = ''
            if color_code == 1:
                color = 'R'
                img.draw_string(blob.x(), blob.y() + 10, 'R')
            elif color_code == 2:
                color = 'G'
                img.draw_string(blob.x(), blob.y() + 10, 'G')
            elif color_code == 4:
                color = 'B'
                img.draw_string(blob.x(), blob.y() + 10, 'B')
            else:
                continue

            # 검출된 블록의 중심에 십자 및 사각형 표시
            img.draw_cross(blob.cx(), blob.cy())
            img.draw_rectangle(blob.rect())
            lcd.display(img, roi=lcd_roi)

            # 로컬 좌표에서 상대 좌표로 변환【366844692684196†screenshot】
            rel_y = (blob.cy() - by)
            rel_x = 210 + (bx - blob.cx())

            # 로봇팔로 보낼 좌표 문자열
            output_str = "{} {}\n".format(rel_x, rel_y)
            uart.write(output_str.encode())
            mirobot_wait_finish()

            # Z축 내려 흡착 후 다시 올림
            uart.write(('Z' + str(high_z) + '\n').encode())
            mirobot_wait_finish()
            uart.write(b"M3 S1000\n")  # 공기펌프 on (흡착)
            mirobot_wait_finish()
            uart.write(b"Z120\n")      # 블록을 들고 상승
            mirobot_wait_finish()

            # 색상에 따라 지정된 위치로 이동
            if color == 'R':
                uart.write(b"X70Y-0Z150\n")
            elif color == 'B':
                uart.write(b"X210Y-0Z150\n")
            elif color == 'G':
                uart.write(b"X140Y-0Z150\n")
            mirobot_wait_finish()

            # 블록을 놓고 펌프 off
            uart.write(b"M3 S0\n")
            mirobot_wait_finish()

            # 한 번 픽앤플레이스를 수행한 후 루프 탈출
            return

        # LCD 업데이트 (색상 블록이 없으면 반복)
        lcd.display(img, roi=lcd_roi)


if __name__ == '__main__':
    main()