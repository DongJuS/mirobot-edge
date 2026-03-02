"""
vision 패키지
--------------
DroidCam 카메라 스트림 + 색깔 블록 인식 + 좌표 변환 모듈.

구성:
  camera.py      - DroidCam MJPEG 스트림 연결
  detector.py    - HSV 색깔 인식 (빨강/파랑/녹색 레고 블록)
  calibration.py - 픽셀 ↔ 로봇 XY 좌표 호모그래피 변환
"""

from .camera import DroidCamStream
from .detector import BlockDetector, DetectedBlock
from .calibration import RobotCalibration

__all__ = [
    "DroidCamStream",
    "BlockDetector",
    "DetectedBlock",
    "RobotCalibration",
]
