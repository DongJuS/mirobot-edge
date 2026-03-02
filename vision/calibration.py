"""
calibration.py
--------------
픽셀 좌표 ↔ 로봇 XY 좌표 변환 모듈 (호모그래피 기반).

호모그래피를 선택한 이유:
  카메라를 수직으로 고정해도 렌즈 왜곡과 미세 기울기가 남는다.
  단순 비례식보다 3×3 호모그래피 행렬이 이 오차를 한꺼번에 보정한다.
  최소 4개 대응점(픽셀 ↔ 로봇 XY mm)이 있으면 OpenCV가 자동 계산해준다.

사용 흐름:
  1. calibration_tool.py로 보정점 수집 → calibration.json 저장
  2. pick_place_demo.py에서 calibration.json 로드
  3. pixel_to_robot()으로 블록 픽셀 위치 → 로봇 XY 변환
"""

import json
import logging
from pathlib import Path

import cv2
import numpy as np

logger = logging.getLogger(__name__)

DEFAULT_CALIB_PATH = "calibration.json"


class RobotCalibration:
    """
    픽셀 ↔ 로봇 XY(mm) 호모그래피 변환기.

    사용 예시:
        calib = RobotCalibration()

        # 캘리브레이션 (보정점 수집 후)
        pixel_pts  = [(100, 200), (300, 200), (300, 400), (100, 400)]
        robot_pts  = [(150, 50),  (250, 50),  (250, -50), (150, -50)]  # mm
        calib.calibrate(pixel_pts, robot_pts)
        calib.save()

        # 이후 사용
        calib = RobotCalibration.load()
        rx, ry = calib.pixel_to_robot(210, 300)
    """

    def __init__(self):
        self._H: np.ndarray | None = None  # 3×3 호모그래피 행렬

    # ─── 캘리브레이션 ───

    def calibrate(
        self,
        pixel_points: list[tuple[int, int]],
        robot_points: list[tuple[float, float]],
    ) -> None:
        """
        픽셀-로봇 대응점으로 호모그래피 행렬 계산.

        Args:
            pixel_points: 카메라 픽셀 좌표 리스트 [(px, py), ...]  최소 4개
            robot_points: 해당 로봇 XY 좌표 리스트 [(rx, ry), ...]  단위: mm

        Raises:
            ValueError: 점 개수가 4개 미만이거나 두 리스트 길이가 다를 때
        """
        if len(pixel_points) != len(robot_points):
            raise ValueError("픽셀 좌표와 로봇 좌표 개수가 다릅니다")
        if len(pixel_points) < 4:
            raise ValueError(f"최소 4개 대응점 필요 (현재 {len(pixel_points)}개)")

        src = np.float32(pixel_points)  # 카메라 픽셀 (입력)
        dst = np.float32(robot_points)  # 로봇 XY mm (출력)

        # RANSAC 옵션: 이상점(outlier)이 섞여 있어도 강건하게 계산
        H, mask = cv2.findHomography(src, dst, cv2.RANSAC, ransacReprojThreshold=5.0)

        if H is None:
            raise RuntimeError("호모그래피 계산 실패 - 대응점을 다시 확인하세요")

        self._H = H
        inliers = int(mask.sum()) if mask is not None else len(pixel_points)
        logger.info(
            f"캘리브레이션 완료: {len(pixel_points)}개 점 중 {inliers}개 사용"
        )

    def pixel_to_robot(self, px: int, py: int) -> tuple[float, float]:
        """
        픽셀 좌표 → 로봇 XY 좌표 변환.

        Args:
            px, py: 카메라 이미지에서의 픽셀 좌표

        Returns:
            (robot_x, robot_y): 로봇 기준 XY 좌표 (mm)

        Raises:
            RuntimeError: 캘리브레이션이 아직 수행되지 않은 경우
        """
        if self._H is None:
            raise RuntimeError("캘리브레이션 먼저 수행 필요 (calibrate() 또는 load())")

        # 호모그래피 적용: [px, py, 1] → [wx, wy, w] → (wx/w, wy/w)
        pt = np.float32([[[px, py]]])
        result = cv2.perspectiveTransform(pt, self._H)
        rx, ry = result[0][0]
        return float(rx), float(ry)

    # ─── 저장 / 로드 ───

    def save(self, path: str = DEFAULT_CALIB_PATH) -> None:
        """
        호모그래피 행렬을 JSON 파일로 저장.

        Args:
            path: 저장 경로 (기본값: calibration.json)
        """
        if self._H is None:
            raise RuntimeError("저장할 캘리브레이션 데이터가 없습니다")

        data = {"homography": self._H.tolist()}
        Path(path).write_text(json.dumps(data, indent=2), encoding="utf-8")
        logger.info(f"캘리브레이션 저장 완료: {path}")

    @classmethod
    def load(cls, path: str = DEFAULT_CALIB_PATH) -> "RobotCalibration":
        """
        JSON 파일에서 캘리브레이션 로드.

        Args:
            path: 파일 경로 (기본값: calibration.json)

        Returns:
            RobotCalibration 인스턴스

        Raises:
            FileNotFoundError: 파일이 없는 경우 → calibration_tool.py 먼저 실행
        """
        p = Path(path)
        if not p.exists():
            raise FileNotFoundError(
                f"캘리브레이션 파일 없음: {path}\n"
                "  calibration_tool.py를 먼저 실행해 캘리브레이션을 수행하세요."
            )

        data = json.loads(p.read_text(encoding="utf-8"))
        calib = cls()
        calib._H = np.float32(data["homography"])
        logger.info(f"캘리브레이션 로드 완료: {path}")
        return calib

    def is_calibrated(self) -> bool:
        return self._H is not None

    def reprojection_error(
        self,
        pixel_points: list[tuple[int, int]],
        robot_points: list[tuple[float, float]],
    ) -> float:
        """
        재투영 오차 계산 (캘리브레이션 정확도 확인용).

        Returns:
            평균 오차 (mm). 낮을수록 좋음. 5mm 이하면 양호.
        """
        if self._H is None:
            raise RuntimeError("캘리브레이션 필요")

        errors = []
        for (px, py), (rx, ry) in zip(pixel_points, robot_points):
            pred_rx, pred_ry = self.pixel_to_robot(px, py)
            err = np.sqrt((pred_rx - rx) ** 2 + (pred_ry - ry) ** 2)
            errors.append(err)

        mean_err = float(np.mean(errors))
        logger.info(f"평균 재투영 오차: {mean_err:.2f} mm")
        return mean_err
