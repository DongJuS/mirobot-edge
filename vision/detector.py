"""
detector.py
-----------
HSV 색공간 기반 레고 블록 색깔 인식 모듈.

빨강/파랑/녹색 블록의 중심 픽셀 좌표와 크기를 검출한다.

HSV를 선택한 이유:
  RGB는 조명 변화에 민감하지만 HSV는 색상(H)과 밝기(V)를 분리하므로
  형광등/자연광 등 조명 환경이 달라져도 인식이 안정적이다.

빨강 특이사항:
  빨강의 Hue 값은 0도와 180도 경계에 걸쳐 있어 (색상환이 원형)
  0~10도와 160~180도 두 범위를 OR 합산해야 한다.
"""

import cv2
import numpy as np
import logging
from dataclasses import dataclass

logger = logging.getLogger(__name__)


# ────────────────────────────────────────────────
# HSV 색깔 범위 (실제 카메라/조명 환경에서 튜닝 필요)
# ────────────────────────────────────────────────

# 각 색깔: [(H_min, S_min, V_min), (H_max, S_max, V_max)] 리스트
# 빨강은 두 범위를 합산

HSV_RANGES: dict[str, list[tuple]] = {
    "red": [
        ((0,   80, 80), (10,  255, 255)),   # Hue 0~10
        ((160, 80, 80), (180, 255, 255)),   # Hue 160~180 (빨강 반대쪽)
    ],
    "green": [
        ((35, 80, 80), (85, 255, 255)),
    ],
    "blue": [
        ((100, 80, 80), (140, 255, 255)),
    ],
}

# 블록으로 인정할 최소 면적 (픽셀²). 잡음·그림자 필터링용.
# 레고 블록이 화면에서 차지하는 크기에 따라 조정 필요.
MIN_BLOCK_AREA = 800


# ────────────────────────────────────────────────
# 데이터 클래스
# ────────────────────────────────────────────────

@dataclass
class DetectedBlock:
    """인식된 블록 1개 정보."""
    color: str                      # "red" | "green" | "blue"
    center_px: tuple[int, int]      # 블록 중심 픽셀 좌표 (x, y)
    area_px: float                  # 블록 면적 (픽셀²)
    bbox: tuple[int, int, int, int] # bounding box (x, y, w, h)


# ────────────────────────────────────────────────
# 검출기
# ────────────────────────────────────────────────

class BlockDetector:
    """
    프레임에서 색깔별 레고 블록을 검출.

    사용 예시:
        detector = BlockDetector()
        blocks = detector.detect(frame)
        debug_frame = detector.draw_debug(frame, blocks)
    """

    def __init__(self, min_area: int = MIN_BLOCK_AREA):
        """
        Args:
            min_area: 블록으로 인정할 최소 픽셀 면적.
                      너무 작으면 잡음을 블록으로 오인식.
                      너무 크면 일부 블록을 놓침.
        """
        self.min_area = min_area

    def detect(self, frame) -> list[DetectedBlock]:
        """
        프레임에서 모든 색깔 블록 검출.

        Args:
            frame: OpenCV BGR 이미지 (numpy.ndarray)

        Returns:
            DetectedBlock 리스트. 면적 큰 순서로 정렬.
        """
        if frame is None:
            return []

        # BGR → HSV 변환
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        blocks: list[DetectedBlock] = []

        for color_name, ranges in HSV_RANGES.items():
            # 여러 범위(빨강의 경우 2개)를 마스크로 합산
            mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
            for (lo, hi) in ranges:
                mask |= cv2.inRange(hsv, lo, hi)

            # 노이즈 제거: 열림(opening) 연산으로 작은 점 제거
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

            # 윤곽선(contour) 검출
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < self.min_area:
                    continue  # 너무 작은 영역 무시

                x, y, w, h = cv2.boundingRect(cnt)
                cx = x + w // 2
                cy = y + h // 2

                blocks.append(DetectedBlock(
                    color=color_name,
                    center_px=(cx, cy),
                    area_px=area,
                    bbox=(x, y, w, h),
                ))

        # 면적 큰 순서로 정렬 (가장 잘 보이는 블록 우선)
        blocks.sort(key=lambda b: b.area_px, reverse=True)
        return blocks

    def draw_debug(self, frame, blocks: list[DetectedBlock]):
        """
        검출 결과를 화면에 표시한 디버그 이미지 반환.

        블록마다 사각형, 중심점, 색깔 라벨을 그린다.

        Args:
            frame: 원본 BGR 이미지
            blocks: detect()가 반환한 블록 리스트

        Returns:
            numpy.ndarray: 주석이 추가된 BGR 이미지
        """
        viz = frame.copy()

        # BGR 표시 색깔 (OpenCV는 BGR 순서)
        draw_colors = {
            "red":   (0,   0,   220),
            "green": (0,   200, 0  ),
            "blue":  (220, 0,   0  ),
        }

        for block in blocks:
            color_bgr = draw_colors.get(block.color, (200, 200, 200))
            x, y, w, h = block.bbox
            cx, cy = block.center_px

            # bounding box
            cv2.rectangle(viz, (x, y), (x + w, y + h), color_bgr, 2)

            # 중심점
            cv2.circle(viz, (cx, cy), 5, color_bgr, -1)

            # 라벨 (색깔명 + 면적)
            label = f"{block.color} ({int(block.area_px)}px)"
            cv2.putText(
                viz, label, (x, y - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_bgr, 2,
            )

        # 검출 요약
        summary = f"Detected: {len(blocks)} blocks"
        cv2.putText(
            viz, summary, (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2,
        )

        return viz
