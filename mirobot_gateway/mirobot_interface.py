"""
mirobot_interface.py
--------------------
Mirobot 로봇팔과의 통신 인터페이스 모듈.

Mirobot은 Serial(USB) 또는 WiFi(TCP) 연결을 지원하며,
G-code 기반 ASCII 프로토콜로 관절 데이터를 주고받습니다.

지원 프로토콜:
  - Serial: 115200 baud, 8N1
  - WiFi TCP: 기본 포트 10000

Mirobot 응답 포맷 예시:
  ok T:0 WCS:0.000,0.000,0.000,0.000,0.000,0.000
  Angle: A1:10.50 A2:-5.20 A3:30.00 A4:0.00 A5:0.00 A6:0.00
"""

import asyncio
import socket
import time
import re
import logging
from dataclasses import dataclass, field
from typing import Optional, Callable, Awaitable
from enum import Enum

import serial
import serial.tools.list_ports

logger = logging.getLogger(__name__)


class ConnectionType(str, Enum):
    SERIAL = "serial"
    WIFI = "wifi"


@dataclass
class MirobotRawData:
    """Mirobot로부터 수신한 raw ASCII 데이터 컨테이너."""
    raw_line: str
    received_at: float = field(default_factory=time.time)
    source: ConnectionType = ConnectionType.SERIAL


@dataclass
class MirobotJointData:
    """파싱된 Mirobot 관절 각도 데이터."""
    j1: float = 0.0  # Base rotation (deg)
    j2: float = 0.0  # Shoulder (deg)
    j3: float = 0.0  # Elbow (deg)
    j4: float = 0.0  # Forearm rotation (deg)
    j5: float = 0.0  # Wrist (deg)
    j6: float = 0.0  # Hand rotation (deg)
    gripper: float = 0.0  # Gripper opening (mm)
    timestamp: float = field(default_factory=time.time)
    is_valid: bool = False

    def to_list(self) -> list[float]:
        return [self.j1, self.j2, self.j3, self.j4, self.j5, self.j6]


class MirobotParser:
    """
    Mirobot ASCII 응답 파서.

    Mirobot 응답 포맷:
      1. 상태 응답: "ok T:0 WCS:x,y,z,rx,ry,rz"
      2. 각도 응답: "Angle: A1:xx.xx A2:xx.xx ... A6:xx.xx"
      3. 그리퍼 응답: "Gripper:xx.xx"
    """

    # Mirobot G-code 응답에서 관절 각도 파싱용 정규식
    ANGLE_PATTERN = re.compile(
        r'A1:([-\d.]+)\s+A2:([-\d.]+)\s+A3:([-\d.]+)\s+'
        r'A4:([-\d.]+)\s+A5:([-\d.]+)\s+A6:([-\d.]+)',
        re.IGNORECASE
    )
    # WCS (Work Coordinate System) 파싱: x,y,z,rx,ry,rz
    WCS_PATTERN = re.compile(
        r'WCS:([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)',
        re.IGNORECASE
    )
    GRIPPER_PATTERN = re.compile(r'Gripper:([-\d.]+)', re.IGNORECASE)

    @classmethod
    def parse(cls, raw: MirobotRawData) -> Optional[MirobotJointData]:
        """
        raw ASCII 라인을 MirobotJointData로 변환.
        파싱 실패 시 None 반환 (예외 대신 None으로 실패를 표현).
        """
        line = raw.raw_line.strip()
        if not line:
            return None

        joint_data = MirobotJointData(timestamp=raw.received_at)

        # 관절 각도 파싱 시도
        angle_match = cls.ANGLE_PATTERN.search(line)
        if angle_match:
            try:
                values = [float(v) for v in angle_match.groups()]
                joint_data.j1, joint_data.j2, joint_data.j3 = values[0], values[1], values[2]
                joint_data.j4, joint_data.j5, joint_data.j6 = values[3], values[4], values[5]
                joint_data.is_valid = True
            except ValueError as e:
                logger.warning(f"Joint angle parse error: {e} | line: {line!r}")
                return None

        # 그리퍼 파싱 (선택적)
        gripper_match = cls.GRIPPER_PATTERN.search(line)
        if gripper_match:
            try:
                joint_data.gripper = float(gripper_match.group(1))
            except ValueError:
                pass

        return joint_data if joint_data.is_valid else None


class MirobotSerialInterface:
    """
    Mirobot Serial(USB) 통신 인터페이스.

    비동기 asyncio 기반으로 동작하며, 수신 데이터를 콜백으로 전달합니다.
    연결 끊김 시 자동 재연결 로직 내장.
    """

    QUERY_ANGLES_CMD = b"?Angle\r\n"     # 관절 각도 쿼리 G-code
    QUERY_GRIPPER_CMD = b"?Gripper\r\n"  # 그리퍼 상태 쿼리

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        polling_interval: float = 0.1,  # 100ms
        on_data: Optional[Callable[[MirobotRawData], Awaitable[None]]] = None,
    ):
        self.port = port
        self.baudrate = baudrate
        self.polling_interval = polling_interval
        self.on_data = on_data
        self._serial: Optional[serial.Serial] = None
        self._running = False
        self._connected = False

    @property
    def is_connected(self) -> bool:
        return self._connected and self._serial is not None and self._serial.is_open

    def connect(self) -> bool:
        """Serial 포트 연결. 성공 시 True 반환."""
        try:
            self._serial = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=1.0,
            )
            self._connected = True
            logger.info(f"Mirobot Serial connected: {self.port} @ {self.baudrate}bps")
            return True
        except serial.SerialException as e:
            logger.error(f"Serial connection failed [{self.port}]: {e}")
            self._connected = False
            return False

    def disconnect(self):
        """Serial 포트 연결 해제."""
        self._running = False
        if self._serial and self._serial.is_open:
            self._serial.close()
        self._connected = False
        logger.info("Mirobot Serial disconnected")

    def send_command(self, cmd: str) -> bool:
        """
        Mirobot에 G-code 명령 전송.
        예: send_command("M20 G90 G0 X100 Y0 Z100\\r\\n")
        """
        if not self.is_connected:
            logger.warning("Cannot send command: not connected")
            return False
        try:
            raw_cmd = (cmd if cmd.endswith('\r\n') else cmd + '\r\n').encode('ascii')
            self._serial.write(raw_cmd)
            logger.debug(f"Sent command: {cmd!r}")
            return True
        except serial.SerialException as e:
            logger.error(f"Command send error: {e}")
            self._connected = False
            return False

    def _read_line(self) -> Optional[str]:
        """Serial 버퍼에서 한 줄 읽기 (블로킹, timeout=1s)."""
        try:
            raw = self._serial.readline()
            if raw:
                return raw.decode('ascii', errors='replace').strip()
        except (serial.SerialException, UnicodeDecodeError) as e:
            logger.error(f"Serial read error: {e}")
            self._connected = False
        return None

    async def run_polling_loop(self):
        """
        비동기 폴링 루프.
        주기적으로 각도 쿼리 → 응답 수신 → 콜백 호출.
        """
        self._running = True
        reconnect_delay = 2.0

        while self._running:
            if not self.is_connected:
                logger.info(f"Attempting reconnect to {self.port}...")
                if not self.connect():
                    await asyncio.sleep(reconnect_delay)
                    continue

            # 관절 각도 쿼리 전송
            try:
                self._serial.write(self.QUERY_ANGLES_CMD)
            except serial.SerialException:
                self._connected = False
                continue

            # 응답 수신 (비동기 executor로 블로킹 I/O 처리)
            loop = asyncio.get_event_loop()
            line = await loop.run_in_executor(None, self._read_line)

            if line and self.on_data:
                raw_data = MirobotRawData(
                    raw_line=line,
                    source=ConnectionType.SERIAL,
                )
                await self.on_data(raw_data)

            await asyncio.sleep(self.polling_interval)


class MirobotWiFiInterface:
    """
    Mirobot WiFi(TCP) 통신 인터페이스.
    Serial 인터페이스와 동일한 콜백 인터페이스 제공.
    """

    def __init__(
        self,
        host: str,
        port: int = 10000,
        polling_interval: float = 0.1,
        on_data: Optional[Callable[[MirobotRawData], Awaitable[None]]] = None,
    ):
        self.host = host
        self.port = port
        self.polling_interval = polling_interval
        self.on_data = on_data
        self._reader: Optional[asyncio.StreamReader] = None
        self._writer: Optional[asyncio.StreamWriter] = None
        self._connected = False
        self._running = False

    @property
    def is_connected(self) -> bool:
        return self._connected and self._writer is not None

    async def connect(self) -> bool:
        try:
            self._reader, self._writer = await asyncio.wait_for(
                asyncio.open_connection(self.host, self.port),
                timeout=5.0,
            )
            self._connected = True
            logger.info(f"Mirobot WiFi connected: {self.host}:{self.port}")
            return True
        except (OSError, asyncio.TimeoutError) as e:
            logger.error(f"WiFi connection failed [{self.host}:{self.port}]: {e}")
            self._connected = False
            return False

    async def send_command(self, cmd: str) -> bool:
        if not self.is_connected:
            return False
        try:
            raw_cmd = (cmd if cmd.endswith('\r\n') else cmd + '\r\n').encode('ascii')
            self._writer.write(raw_cmd)
            await self._writer.drain()
            return True
        except OSError as e:
            logger.error(f"WiFi send error: {e}")
            self._connected = False
            return False

    async def run_polling_loop(self):
        self._running = True
        while self._running:
            if not self.is_connected:
                if not await self.connect():
                    await asyncio.sleep(2.0)
                    continue

            # 각도 쿼리
            await self.send_command("?Angle")
            try:
                line_bytes = await asyncio.wait_for(
                    self._reader.readline(), timeout=2.0
                )
                line = line_bytes.decode('ascii', errors='replace').strip()
                if line and self.on_data:
                    raw_data = MirobotRawData(
                        raw_line=line,
                        source=ConnectionType.WIFI,
                    )
                    await self.on_data(raw_data)
            except asyncio.TimeoutError:
                logger.warning("WiFi read timeout")

            await asyncio.sleep(self.polling_interval)


# --- 유틸리티 함수 ---

def list_available_ports() -> list[str]:
    """Windows에서 사용 가능한 COM 포트 목록 반환."""
    ports = serial.tools.list_ports.comports()
    return [p.device for p in ports]


def build_move_command(
    j1: float = 0, j2: float = 0, j3: float = 0,
    j4: float = 0, j5: float = 0, j6: float = 0,
    speed: int = 2000,
) -> str:
    """
    Mirobot 관절 이동 G-code 명령 생성.
    예: M20 G90 G0 J1 J2 J3 J4 J5 J6 F2000

    Mirobot G-code 포맷:
      M20 G90 G0 A{j1} B{j2} C{j3} D{j4} E{j5} F{j6} F{speed}
    """
    return (
        f"M20 G90 G0 "
        f"A{j1:.2f} B{j2:.2f} C{j3:.2f} "
        f"D{j4:.2f} E{j5:.2f} F{j6:.2f} "
        f"F{speed}\r\n"
    )


def build_gripper_command(position: float, speed: int = 500) -> str:
    """그리퍼 제어 명령 생성. position: 0(닫힘)~35(완전 개방) mm."""
    position = max(0.0, min(35.0, position))
    return f"M21 G90 G0 T{position:.1f} F{speed}\r\n"
