"""
calibration_tool.py
-------------------
카메라-로봇 좌표 캘리브레이션 대화형 도구.

사용법:
  python calibration_tool.py

절차:
  1. DroidCam 스트림이 연결되면 카메라 화면이 뜬다.
  2. 터미널에서 지시하는 로봇 XY 좌표 위치에 블록을 올려놓는다.
  3. 카메라 화면에서 블록 중심을 마우스로 클릭한다.
  4. 4~6점을 수집하면 호모그래피가 계산되고 calibration.json에 저장된다.

전제:
  - 로봇은 수동으로 티칭 포인트를 알고 있어야 함 (또는 미리 이동해두기)
  - DroidCam 앱이 폰에서 실행 중이어야 함 (IP: 192.168.0.63, Port: 4747)
    # 사무실 백업: IP 192.168.200.5, Port 4747
"""

import cv2
import numpy as np
import logging

from vision.camera import DroidCamStream, DEFAULT_PHONE_IP, DEFAULT_PORT
from vision.calibration import RobotCalibration

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
)
logger = logging.getLogger(__name__)

# ────────────────────────────────────────────────
# 캘리브레이션 포인트 (로봇 좌표, mm)
# 실제 로봇 작업 공간에 맞게 수정 필요
# ────────────────────────────────────────────────
CALIB_ROBOT_POINTS = [
    (200,   0),   # 포인트 1: X=200mm, Y=0mm
    (200,  80),   # 포인트 2: X=200mm, Y=80mm
    (200, -80),   # 포인트 3: X=200mm, Y=-80mm
    (150,   0),   # 포인트 4: X=150mm, Y=0mm
    (150,  80),   # 포인트 5: X=150mm, Y=80mm
    (150, -80),   # 포인트 6: X=150mm, Y=-80mm
]


class CalibrationTool:
    """
    마우스 클릭으로 픽셀 좌표를 수집하고 호모그래피를 계산하는 도구.
    """

    WINDOW = "Calibration Tool"

    def __init__(self, camera: DroidCamStream, robot_points: list):
        self.camera = camera
        self.robot_points = robot_points
        self.pixel_points: list[tuple[int, int]] = []
        self._last_click: tuple[int, int] | None = None
        self._current_idx = 0

    def _on_mouse(self, event, x, y, flags, param):
        """마우스 클릭 이벤트 핸들러."""
        if event == cv2.EVENT_LBUTTONDOWN:
            self._last_click = (x, y)

    def run(self) -> RobotCalibration | None:
        """
        캘리브레이션 수집 루프 실행.

        Returns:
            완성된 RobotCalibration 인스턴스, 또는 취소 시 None
        """
        cv2.namedWindow(self.WINDOW)
        cv2.setMouseCallback(self.WINDOW, self._on_mouse)

        logger.info("캘리브레이션 시작")
        logger.info(f"총 {len(self.robot_points)}개 포인트 수집 예정")
        logger.info("ESC: 취소 | 클릭: 포인트 등록 | 스페이스: 재촬영")

        while self._current_idx < len(self.robot_points):
            frame = self.camera.get_frame()
            if frame is None:
                continue

            rx, ry = self.robot_points[self._current_idx]
            n_total = len(self.robot_points)
            n_done  = self._current_idx

            # 안내 텍스트
            viz = frame.copy()
            self._draw_guide(viz, rx, ry, n_done, n_total)

            # 이미 수집한 포인트 표시
            for i, (px, py) in enumerate(self.pixel_points):
                cv2.circle(viz, (px, py), 7, (0, 255, 0), -1)
                cv2.putText(
                    viz, str(i + 1), (px + 8, py - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1,
                )

            cv2.imshow(self.WINDOW, viz)
            key = cv2.waitKey(30)

            if key == 27:  # ESC
                logger.info("캘리브레이션 취소")
                cv2.destroyAllWindows()
                return None

            # 마우스 클릭 처리
            if self._last_click is not None:
                px, py = self._last_click
                self._last_click = None
                self.pixel_points.append((px, py))
                logger.info(
                    f"포인트 {self._current_idx + 1} 등록: "
                    f"픽셀=({px}, {py}) ↔ 로봇=({rx}, {ry})mm"
                )
                self._current_idx += 1

        cv2.destroyAllWindows()

        # 호모그래피 계산
        logger.info("호모그래피 계산 중...")
        calib = RobotCalibration()
        calib.calibrate(self.pixel_points, self.robot_points)

        # 재투영 오차 확인
        err = calib.reprojection_error(self.pixel_points, self.robot_points)
        if err > 10.0:
            logger.warning(
                f"재투영 오차가 큽니다: {err:.1f}mm\n"
                "카메라 흔들림, 잘못된 클릭 등을 확인하고 재실행하세요."
            )
        else:
            logger.info(f"캘리브레이션 품질 양호: 평균 오차 {err:.1f}mm")

        return calib

    def _draw_guide(self, viz, rx: float, ry: float, n_done: int, n_total: int):
        """화면에 안내 텍스트와 로봇 좌표 미니맵을 그린다."""
        lines = [
            f"Point {n_done + 1}/{n_total}",
            f"Robot XY: X={rx:.0f}, Y={ry:.0f} mm",
            "Place block at this pos & click center",
        ]
        y0 = 35
        for i, line in enumerate(lines):
            cv2.putText(
                viz, line, (15, y0 + i * 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 220, 255), 2,
            )
        self._draw_mini_map(viz, n_done)

    def _draw_mini_map(self, viz, n_done: int):
        """우측 상단에 로봇 좌표 미니맵과 XY 축 방향 화살표를 그린다.

        레이아웃:
          - 가로축 = Robot Y  (오른쪽이 Y+)
          - 세로축 = Robot X  (위쪽이 X+, 즉 로봇에서 더 멀리)
        """
        w = viz.shape[1]
        MAP_W, MAP_H = 230, 155
        MAP_X = w - MAP_W - 15
        MAP_Y = 10
        PAD = 30  # 축 화살표 여백

        # 반투명 배경
        roi = viz[MAP_Y:MAP_Y + MAP_H, MAP_X:MAP_X + MAP_W]
        roi[:] = (roi * 0.35).astype(np.uint8)
        cv2.rectangle(viz, (MAP_X, MAP_Y), (MAP_X + MAP_W, MAP_Y + MAP_H),
                      (140, 140, 140), 1)

        # 로봇 좌표 범위
        all_rx = [p[0] for p in self.robot_points]
        all_ry = [p[1] for p in self.robot_points]
        rx_min, rx_max = min(all_rx), max(all_rx)
        ry_min, ry_max = min(all_ry), max(all_ry)
        rx_span = max(rx_max - rx_min, 1)
        ry_span = max(ry_max - ry_min, 1)
        inner_w = MAP_W - 2 * PAD
        inner_h = MAP_H - 2 * PAD

        def to_map(rx, ry):
            mx = MAP_X + PAD + int((ry - ry_min) / ry_span * inner_w)
            my = MAP_Y + PAD + inner_h - int((rx - rx_min) / rx_span * inner_h)
            return mx, my

        # ── 축 화살표 ──
        cx = MAP_X + MAP_W // 2
        cy = MAP_Y + MAP_H // 2
        AXIS_COLOR = (110, 110, 110)

        # Y축 (수평)
        cv2.arrowedLine(viz,
                        (MAP_X + PAD - 6, cy), (MAP_X + MAP_W - PAD + 6, cy),
                        AXIS_COLOR, 1, tipLength=0.07)
        cv2.putText(viz, "Y-", (MAP_X + 3, cy + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, AXIS_COLOR, 1)
        cv2.putText(viz, "Y+", (MAP_X + MAP_W - PAD + 8, cy + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, AXIS_COLOR, 1)

        # X축 (수직)
        cv2.arrowedLine(viz,
                        (cx, MAP_Y + MAP_H - PAD + 6), (cx, MAP_Y + PAD - 6),
                        AXIS_COLOR, 1, tipLength=0.07)
        cv2.putText(viz, "X+", (cx + 3, MAP_Y + PAD - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.33, AXIS_COLOR, 1)

        # ── 캘리브레이션 포인트 ──
        for i, (prx, pry) in enumerate(self.robot_points):
            mx, my = to_map(prx, pry)
            if i < n_done:
                color, r = (50, 210, 50), 5      # 완료: 초록
            elif i == n_done:
                color, r = (0, 220, 255), 7      # 현재: 노란색
                cv2.circle(viz, (mx, my), r + 4, color, 1)  # 강조 링
            else:
                color, r = (70, 70, 70), 5       # 대기: 회색
            cv2.circle(viz, (mx, my), r, color, -1)
            cv2.putText(viz, str(i + 1), (mx + 5, my - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.32, color, 1)

        # ── 타이틀 / 현재 포인트 안내 ──
        cv2.putText(viz, "Robot Map", (MAP_X + 5, MAP_Y + 11),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.38, (190, 190, 190), 1)


# ────────────────────────────────────────────────
# 검증용 테스트 (캘리브레이션 완료 후)
# ────────────────────────────────────────────────

def verify_calibration(camera: DroidCamStream, calib: RobotCalibration):
    """
    캘리브레이션 검증: 화면 클릭 → 로봇 XY 출력.
    실제 로봇을 그 위치로 이동해서 정확도를 눈으로 확인한다.
    """
    WINDOW = "Calibration Verify (click to check | ESC exit)"
    cv2.namedWindow(WINDOW)

    last_click = [None]

    def on_mouse(event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            last_click[0] = (x, y)

    cv2.setMouseCallback(WINDOW, on_mouse)
    logger.info("검증 모드: 블록 클릭 → 로봇 XY 좌표 출력 (ESC 종료)")

    while True:
        frame = camera.get_frame()
        if frame is None:
            continue

        viz = frame.copy()
        cv2.putText(
            viz, "Click to verify | ESC to exit", (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 220, 255), 2,
        )

        if last_click[0]:
            px, py = last_click[0]
            rx, ry = calib.pixel_to_robot(px, py)
            result = f"Pixel({px},{py}) -> Robot X={rx:.1f}, Y={ry:.1f} mm"
            logger.info(result)
            cv2.circle(viz, (px, py), 7, (0, 255, 255), -1)
            cv2.putText(
                viz, f"X={rx:.0f}, Y={ry:.0f}mm", (px + 10, py),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2,
            )
            last_click[0] = None

        cv2.imshow(WINDOW, viz)
        if cv2.waitKey(30) == 27:
            break

    cv2.destroyAllWindows()


# ────────────────────────────────────────────────
# 메인
# ────────────────────────────────────────────────

def main():
    print("=" * 55)
    print("  카메라-로봇 캘리브레이션 도구")
    print("=" * 55)
    print(f"  DroidCam: http://{DEFAULT_PHONE_IP}:{DEFAULT_PORT}/video")
    # Office backup:
    # print("  DroidCam: http://192.168.200.5:4747/video")
    print(f"  수집 포인트 수: {len(CALIB_ROBOT_POINTS)}개")
    print("=" * 55)

    camera = DroidCamStream()
    if not camera.connect():
        print("\nDroidCam 연결 실패. IP/Port를 확인하세요.")
        return

    try:
        tool = CalibrationTool(camera, CALIB_ROBOT_POINTS)
        calib = tool.run()

        if calib is None:
            print("캘리브레이션 취소됨")
            return

        # 저장
        calib.save("calibration.json")
        print("\ncalibration.json 저장 완료")

        # 검증 여부 확인
        answer = input("\n검증 모드로 이동할까요? (y/N): ").strip().lower()
        if answer == "y":
            verify_calibration(camera, calib)

    finally:
        camera.release()
        print("종료")


if __name__ == "__main__":
    main()
