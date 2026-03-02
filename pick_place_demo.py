"""
pick_place_demo.py
------------------
색깔 블록 인식 → Pick & Place 메인 데모.

실행 전 준비:
  1. calibration_tool.py로 캘리브레이션 완료 (calibration.json 필요)
  2. DroidCam 앱 실행 (IP: 192.168.0.63, Port: 4747)
     # 사무실 백업: IP 192.168.200.5, Port 4747
  3. Mirobot COM 포트 확인 (.env의 MIROBOT_PORT 또는 아래 SERIAL_PORT 변수)
  4. main.py(게이트웨이)는 종료 (COM 포트 충돌 방지)

실행:
  python pick_place_demo.py

동작:
  카메라에서 블록을 인식 → 가장 큰 블록부터 색깔별 목적지로 pick & place
  'q' 또는 ESC: 종료
  'p': 수동으로 pick & place 1회 실행
  's': 연속 자동 모드 토글

주의:
  - 로봇이 움직이는 동안 주변에 사람이 없는지 확인할 것
  - 비상시 MIROBOT 전원 차단 또는 USB 분리
"""

import math
import time
import serial
import logging
import cv2

from vision.camera import DroidCamStream, DEFAULT_PHONE_IP, DEFAULT_PORT
from vision.detector import BlockDetector
from vision.calibration import RobotCalibration

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
)
logger = logging.getLogger(__name__)


# ────────────────────────────────────────────────
# 설정값 (환경에 맞게 조정)
# ────────────────────────────────────────────────

SERIAL_PORT   = "COM3"       # Mirobot 포트 (.env MIROBOT_PORT 참고)
SERIAL_BAUD   = 115200

# 높이 값 (mm). 로봇 기준 Z축 높이.
# 실제 로봇+블록 높이에 맞게 조정 필요.
APPROACH_Z    = 80           # 이동 시 안전 높이 (블록 위)
PICK_Z        = -50          # 블록을 집는 높이
PLACE_Z       = -40          # 블록을 놓는 높이

MOVE_SPEED    = 1500         # mm/s
GRIP_PWM      = 1000         # 그리퍼 닫기 세기 (0~1000)
GRIP_DELAY    = 0.8          # 그리퍼 동작 대기 (초)
MOVE_DELAY    = 2.0          # 이동 완료 대기 (초, 이동 거리에 따라 조정)

# 색깔별 목적지 좌표 (로봇 XY, mm)
# 실제 작업 공간 크기와 위치에 맞게 수정 필요
PLACE_POSITIONS: dict[str, tuple[float, float]] = {
    "red":   (200.0,  100.0),
    "green": (200.0, -100.0),
    "blue":  (150.0,   0.0),
}

# 그리퍼 작동 시 사용하는 고정 손목/팔꿈치 자세
# 수직 하강을 위한 관절 각도 (J2~J6). 실제 로봇으로 튜닝 필요.
GRIP_JOINTS = {
    "j2": 0.0,
    "j3": 0.0,
    "j4": 0.0,
    "j5": 90.0,   # 손목을 아래로
    "j6": 0.0,
}


# ────────────────────────────────────────────────
# 시리얼 헬퍼
# ────────────────────────────────────────────────

def send_serial(ser: serial.Serial, cmd: str, wait: float = 0.1) -> str:
    """
    G-code / M-code 명령을 시리얼로 전송하고 응답을 반환.

    wait: 명령 전송 후 응답 대기 시간 (초)
    """
    cmd_bytes = (cmd.strip() + "\r\n").encode("ascii")
    ser.write(cmd_bytes)
    logger.debug(f"TX: {cmd.strip()}")
    time.sleep(wait)

    response = ""
    if ser.in_waiting:
        response = ser.read(ser.in_waiting).decode("ascii", errors="ignore").strip()
        logger.debug(f"RX: {response}")
    return response


# ────────────────────────────────────────────────
# 역기구학 (IK)
# ────────────────────────────────────────────────

# Mirobot W1 링크 길이 (mm). 실측 후 조정 필요.
IK_L1 = 65.0    # 베이스 ~ 어깨 관절 수직 오프셋
IK_L2 = 108.0   # 상완 (어깨 ~ 팔꿈치)
IK_L3 = 108.5   # 전완 (팔꿈치 ~ 손목)
IK_L4 = 30.0    # 손목 ~ 엔드이펙터 (수직 방향)


def cartesian_to_joints(x: float, y: float, z: float) -> tuple[float, float, float, float, float, float]:
    """
    Cartesian XYZ(mm) → 관절각(도) 변환. 엔드이펙터 수직 하강 자세 기준.

    반환: (j1, j2, j3, j4, j5, j6)
      j1: 베이스 방위각 (atan2)
      j2: 어깨
      j3: 팔꿈치
      j4: 전완 롤 (0 고정)
      j5: 손목 피치 (수직 유지)
      j6: 손목 롤 (0 고정)

    Raises:
        ValueError: 목표 위치가 작업 반경을 벗어날 때
    """
    # J1: 베이스 방위각
    j1 = math.degrees(math.atan2(y, x))

    # 손목 목표 위치 (엔드이펙터에서 IK_L4 위, 어깨 기준 상대좌표)
    r  = math.sqrt(x**2 + y**2)   # XY 수평 거리
    wz = z + IK_L4 - IK_L1        # 어깨 기준 손목 높이

    # 2링크 평면 IK (IK_L2, IK_L3 으로 r, wz 도달)
    d = math.sqrt(r**2 + wz**2)
    max_reach = IK_L2 + IK_L3 - 1.0
    if d > max_reach:
        raise ValueError(
            f"도달 불가: r={r:.1f}, z={z:.1f}, d={d:.1f} > max {max_reach:.1f}mm"
        )

    # J3 (팔꿈치): 코사인 법칙
    cos_j3 = (d**2 - IK_L2**2 - IK_L3**2) / (2 * IK_L2 * IK_L3)
    cos_j3 = max(-1.0, min(1.0, cos_j3))
    j3 = math.degrees(math.acos(cos_j3))      # 팔꿈치 elbow-up (양수)

    # J2 (어깨): atan2 + 코사인 법칙
    alpha    = math.atan2(wz, r)
    cos_beta = (IK_L2**2 + d**2 - IK_L3**2) / (2 * IK_L2 * d)
    beta     = math.acos(max(-1.0, min(1.0, cos_beta)))
    j2       = math.degrees(alpha + beta)

    # J5 (손목): 엔드이펙터 수직 유지 (J2 + J3 + J5 = 90°)
    j5 = 90.0 - j2 - j3

    return j1, j2, j3, 0.0, j5, 0.0


# ────────────────────────────────────────────────
# 로봇 동작 함수
# ────────────────────────────────────────────────

def move_to(ser: serial.Serial, x: float, y: float, z: float, speed: int = MOVE_SPEED) -> bool:
    """
    Cartesian XYZ → IK → M21 관절 명령으로 이동.
    엔드이펙터 수직 하강 자세 유지.
    반환: 성공 시 True, IK 실패 시 False
    """
    try:
        j1, j2, j3, j4, j5, j6 = cartesian_to_joints(x, y, z)
    except ValueError as e:
        logger.error(f"IK 실패 — 이동 건너뜀: {e}")
        return False

    cmd = (
        f"M21 G90 G01 "
        f"X{j1:.2f} Y{j2:.2f} Z{j3:.2f} "
        f"A{j4:.2f} B{j5:.2f} C{j6:.2f} "
        f"F{speed}"
    )
    send_serial(ser, cmd, wait=MOVE_DELAY)
    logger.info(
        f"이동: ({x:.1f}, {y:.1f}, {z:.1f})mm → "
        f"J=({j1:.1f}, {j2:.1f}, {j3:.1f}, {j4:.1f}, {j5:.1f}, {j6:.1f})°"
    )
    return True


def grip(ser: serial.Serial):
    """그리퍼 닫기 (블록 집기)."""
    send_serial(ser, f"M3S{GRIP_PWM}", wait=GRIP_DELAY)
    logger.info(f"그리퍼 닫음 (PWM={GRIP_PWM})")


def release(ser: serial.Serial):
    """그리퍼 열기 (블록 놓기)."""
    send_serial(ser, "M7", wait=0.3)   # 밸브 열기
    send_serial(ser, "M3S0", wait=GRIP_DELAY)  # PWM 초기화
    logger.info("그리퍼 열음")


def go_home(ser: serial.Serial):
    """홈 포지션으로 이동 (모든 관절 0도)."""
    send_serial(ser, "M21 G90 G01 X0 Y0 Z0 A0 B0 C0 F1000", wait=MOVE_DELAY)
    logger.info("홈 포지션 이동")


# ────────────────────────────────────────────────
# Pick & Place 시퀀스
# ────────────────────────────────────────────────

def pick_and_place(ser: serial.Serial, pick_x: float, pick_y: float, color: str):
    """
    블록 집어서 색깔별 목적지에 놓기.

    순서:
      1. 블록 위 접근 위치로 이동 (APPROACH_Z 높이)
      2. 블록 높이로 하강 (PICK_Z)
      3. 그리퍼 닫기
      4. 접근 높이로 상승
      5. 목적지 위 접근 위치로 이동
      6. 놓기 높이로 하강 (PLACE_Z)
      7. 그리퍼 열기
      8. 접근 높이로 상승
    """
    place_x, place_y = PLACE_POSITIONS[color]

    logger.info(f"=== Pick & Place 시작: {color} 블록 ===")

    # 1. 블록 위 접근
    logger.info(f"[1/8] 블록 위 접근 ({pick_x:.0f}, {pick_y:.0f}, {APPROACH_Z})")
    if not move_to(ser, pick_x, pick_y, APPROACH_Z):
        logger.error("Pick & Place 중단: 블록 접근 위치에 도달 불가")
        return

    # 2. 블록 높이로 하강
    logger.info(f"[2/8] 블록 높이 하강 Z={PICK_Z}")
    if not move_to(ser, pick_x, pick_y, PICK_Z):
        logger.error("Pick & Place 중단: 블록 높이에 도달 불가")
        return

    # 3. 집기
    logger.info("[3/8] 그리퍼 닫기")
    grip(ser)

    # 4. 상승
    logger.info(f"[4/8] 상승 Z={APPROACH_Z}")
    move_to(ser, pick_x, pick_y, APPROACH_Z)

    # 5. 목적지 위 이동
    logger.info(f"[5/8] 목적지 이동 ({place_x:.0f}, {place_y:.0f})")
    move_to(ser, place_x, place_y, APPROACH_Z)

    # 6. 놓기 높이 하강
    logger.info(f"[6/8] 놓기 높이 하강 Z={PLACE_Z}")
    move_to(ser, place_x, place_y, PLACE_Z)

    # 7. 놓기
    logger.info("[7/8] 그리퍼 열기")
    release(ser)

    # 8. 상승
    logger.info(f"[8/8] 상승 Z={APPROACH_Z}")
    move_to(ser, place_x, place_y, APPROACH_Z)

    logger.info(f"=== Pick & Place 완료: {color} ===")


# ────────────────────────────────────────────────
# 메인 루프
# ────────────────────────────────────────────────

def main():
    print("=" * 55)
    print("  Pick & Place 데모")
    print("=" * 55)
    print(f"  DroidCam : http://{DEFAULT_PHONE_IP}:{DEFAULT_PORT}/video")
    # Office backup:
    # print("  DroidCam : http://192.168.200.5:4747/video")
    print(f"  Serial   : {SERIAL_PORT} @ {SERIAL_BAUD}bps")
    print("=" * 55)
    print("  키: p=1회 실행 | s=자동 토글 | q/ESC=종료")
    print()

    # 캘리브레이션 로드
    try:
        calib = RobotCalibration.load("calibration.json")
    except FileNotFoundError as e:
        print(f"오류: {e}")
        return

    # 카메라 연결
    camera = DroidCamStream()
    if not camera.connect():
        print("DroidCam 연결 실패")
        return

    # 시리얼 연결
    try:
        ser = serial.Serial(
            SERIAL_PORT, SERIAL_BAUD,
            timeout=1, write_timeout=None, # Write timeout 제거 (Windows 환경 보호)
            rtscts=False, dsrdtr=False,
        )
        logger.info(f"시리얼 연결: {SERIAL_PORT}")
        time.sleep(1.5)  # 연결 안정화 대기
    except serial.SerialException as e:
        print(f"시리얼 포트 오류: {e}")
        camera.release()
        return

    detector = BlockDetector()
    auto_mode = False
    last_pick_time = 0.0

    WINDOW = "Pick & Place Demo"
    cv2.namedWindow(WINDOW)

    try:
        while True:
            frame = camera.get_frame()
            if frame is None:
                continue

            blocks = detector.detect(frame)
            viz = detector.draw_debug(frame, blocks)

            # 모드 표시
            mode_text = "AUTO" if auto_mode else "MANUAL (p=run)"
            cv2.putText(
                viz, mode_text, (10, viz.shape[0] - 15),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 100) if auto_mode else (0, 200, 255), 2,
            )

            cv2.imshow(WINDOW, viz)
            key = cv2.waitKey(30) & 0xFF

            if key in (ord('q'), 27):  # q 또는 ESC
                break

            elif key == ord('s'):
                auto_mode = not auto_mode
                logger.info(f"자동 모드: {'ON' if auto_mode else 'OFF'}")

            # 수동 또는 자동 pick & place 실행
            do_pick = (key == ord('p')) or (auto_mode and time.time() - last_pick_time > 5.0)

            if do_pick and blocks:
                # 가장 큰 블록 (가장 가까운 것) 선택
                target = blocks[0]
                if target.color not in PLACE_POSITIONS:
                    logger.warning(f"목적지 미정의 색깔: {target.color}")
                    continue

                rx, ry = calib.pixel_to_robot(*target.center_px)
                
                # 로봇 도달 가능 반경 (수직 하강 기준 약 215mm) 사전 체크
                r = math.sqrt(rx**2 + ry**2)
                if r > 210:
                    logger.warning(
                        f"타겟({target.color})이 너무 멉니다! "
                        f"로봇=({rx:.0f}, {ry:.0f})mm, 거리={r:.0f}mm > 210mm. "
                        "블록을 로봇 기준 200mm 안쪽으로 옮겨주세요."
                    )
                    last_pick_time = time.time()
                    continue

                logger.info(
                    f"타겟: {target.color} 블록 | "
                    f"픽셀=({target.center_px[0]},{target.center_px[1]}) | "
                    f"로봇=({rx:.0f}, {ry:.0f})mm"
                )

                try:
                    pick_and_place(ser, rx, ry, target.color)
                    go_home(ser)
                except Exception as e:
                    logger.error(f"동작 중 에러 발생: {e}")
                
                last_pick_time = time.time()

    finally:
        try:
            go_home(ser)
        except serial.SerialTimeoutException:
            logger.warning("종료 시 go_home() 시리얼 타임아웃 — 무시하고 종료")
        ser.close()
        camera.release()
        cv2.destroyAllWindows()
        logger.info("종료")


if __name__ == "__main__":
    main()
