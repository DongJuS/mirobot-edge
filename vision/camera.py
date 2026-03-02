"""
camera.py
---------
DroidCam WiFi 스트림 연결 모듈.

DroidCam 설정 (확인된 값):
  - WiFi IP : 192.168.0.63
  - Port    : 4747
  - 스트림 URL : http://192.168.0.63:4747/video

PC와 폰이 같은 WiFi에 연결되어 있어야 하며,
DroidCam 앱이 폰에서 실행 중이어야 한다.
"""

import cv2
import logging

logger = logging.getLogger(__name__)

# 확인된 DroidCam 접속 정보 (환경에 맞게 변경)
DEFAULT_PHONE_IP = "192.168.0.63"
DEFAULT_PORT = 4747
# Office backup (old environment):
# DEFAULT_PHONE_IP = "192.168.200.5"
# DEFAULT_PORT = 4747


class DroidCamStream:
    """
    DroidCam WiFi 스트림을 OpenCV VideoCapture로 연결.

    사용 예시:
        cam = DroidCamStream()          # 기본 IP/Port 사용
        cam.connect()
        frame = cam.get_frame()
        cam.release()

    또는 컨텍스트 매니저로:
        with DroidCamStream() as cam:
            frame = cam.get_frame()
    """

    def __init__(
        self,
        phone_ip: str = DEFAULT_PHONE_IP,
        port: int = DEFAULT_PORT,
    ):
        """
        Args:
            phone_ip: 핸드폰 IP 주소 (기본값: 192.168.0.63)
            port    : DroidCam 포트  (기본값: 4747)
        """
        self.phone_ip = phone_ip
        self.port = port
        self.url = f"http://{phone_ip}:{port}/video"
        self._cap: cv2.VideoCapture | None = None

    def connect(self) -> bool:
        """
        스트림 연결.

        Returns:
            True : 연결 성공
            False: 연결 실패 (IP/포트 확인 필요)
        """
        logger.info(f"DroidCam 연결 시도: {self.url}")
        self._cap = cv2.VideoCapture(self.url)

        if not self._cap.isOpened():
            logger.error(
                f"DroidCam 연결 실패: {self.url}\n"
                "확인 사항:\n"
                "  1. 폰에서 DroidCam 앱이 실행 중인지\n"
                "  2. PC와 폰이 같은 WiFi에 연결되어 있는지\n"
                f"  3. IP가 {self.phone_ip} 로 맞는지 (앱 화면에서 확인)"
            )
            return False

        logger.info(f"DroidCam 연결 성공: {self.url}")
        return True

    def get_frame(self):
        """
        최신 프레임 1장 반환.

        Returns:
            numpy.ndarray: BGR 이미지 (H × W × 3)
            None         : 프레임 읽기 실패 (스트림 끊김 등)
        """
        if self._cap is None or not self._cap.isOpened():
            logger.warning("카메라 미연결 상태에서 get_frame() 호출")
            return None

        ret, frame = self._cap.read()
        if not ret:
            logger.warning("프레임 읽기 실패 - 스트림이 끊겼을 수 있음")
            return None

        return frame

    def is_connected(self) -> bool:
        return self._cap is not None and self._cap.isOpened()

    def release(self):
        """스트림 연결 해제."""
        if self._cap:
            self._cap.release()
            self._cap = None
            logger.info("DroidCam 연결 해제")

    # ─── 컨텍스트 매니저 지원 ───

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *_):
        self.release()
