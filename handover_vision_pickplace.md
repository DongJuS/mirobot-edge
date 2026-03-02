# 인수인계 문서: 카메라 블록 인식 + Pick & Place

작성일: 2026-03-01
작업 범위: `vision/` 모듈 및 pick & place 시나리오 초기 구현

---

## 1. 프로젝트 컨텍스트

**목표**: 고정된 핸드폰 카메라(수직 bird's eye)로 빨강/파랑/녹색 레고 블록을 인식하고,
색깔별로 지정 위치에 자동 pick & place 수행.

**전체 시스템에서의 위치**:
```
핸드폰 카메라 (DroidCam WiFi)
    ↓ MJPEG 스트림
OpenCV 색깔 인식 (vision/)
    ↓ 블록 픽셀 좌표
호모그래피 변환 (calibration.json)
    ↓ 로봇 XY 좌표 (mm)
Mirobot 시리얼 명령 (COM6, 115200bps)
    ↓
로봇 팔 pick & place
```

**이 작업은 `mirobot_gateway.py`(게이트웨이)와 별개 독립 프로세스로 실행**한다.
pick_place_demo.py 실행 전에 mirobot_gateway.py는 종료해야 한다. (COM 포트 충돌)

---

## 2. 생성된 파일 목록

| 파일 | 역할 | 상태 |
|------|------|------|
| `senario_phone_color_pick_place.md` | 설계 근거 문서 (왜 이런 구조인지) | 완료 |
| `vision/__init__.py` | 패키지 init | 완료 |
| `vision/camera.py` | DroidCam MJPEG 스트림 연결 | 완료, 연결 확인됨 |
| `vision/detector.py` | HSV 색깔 인식 (빨강/파랑/녹색) | 완료 (미테스트) |
| `vision/calibration.py` | 픽셀 ↔ 로봇 XY 호모그래피 변환 | 완료 (미테스트) |
| `calibration_tool.py` | 캘리브레이션 대화형 도구 | 완료, 실행 확인됨 |
| `pick_place_demo.py` | Pick & Place 메인 실행 | 완료 (미실행) |
| `calibration.json` | 호모그래피 행렬 저장 파일 | **미생성** (캘리브레이션 후 생성됨) |

---

## 3. 현재 상태

### 완료된 것

**DroidCam 연결 성공** — `python calibration_tool.py` 실행 시 카메라 화면 출력 확인.
브라우저와 Python 모두 동시 접속 가능.

- 원인: WireGuard VPN AllowedIPs에 `192.168.200.0/24`가 포함되어 있어
  Python 트래픽이 VPN 터널로 라우팅됨 → VPN 서버에서 거부
- 해결: AllowedIPs에서 `192.168.200.0/24` 제거 → 해당 대역 트래픽이 WiFi 직접 연결로 전환

---

### 현재 막혀 있는 곳 — OpenCV 한글 인코딩 문제

`calibration_tool.py` 실행 시 OpenCV 화면의 한글 안내 텍스트가 `???`로 표시됨.

**원인**: OpenCV의 `cv2.putText()`는 ASCII만 지원하며 한글(유니코드)을 렌더링할 수 없다.
Windows 터미널 인코딩 문제가 아니라 OpenCV 자체의 폰트 한계다.

**영향받는 파일**:
- `calibration_tool.py` — OpenCV 창 안내 텍스트 (`포인트 1/6`, `로봇 위치: X=...` 등)
- `vision/detector.py` — `draw_debug()` 의 색깔 라벨 (영어라 영향 없음)

**해결 방법 (둘 중 선택)**:

방법 A — OpenCV 텍스트를 영어로 교체 (간단):
  `calibration_tool.py`의 `_draw_guide()` 메서드 내 한글 문자열을 영어로 변경.
  예: `"포인트 수집"` → `"Click block center"`, `"로봇 위치"` → `"Robot XY"`

방법 B — PIL(Pillow)로 한글 렌더링 후 OpenCV에 합성 (복잡하지만 한글 유지):
  ```python
  from PIL import ImageFont, ImageDraw, Image
  # OpenCV 프레임을 PIL로 변환 → 한글 텍스트 그리기 → 다시 OpenCV로 변환
  ```
  이 경우 `pip install Pillow` 추가 설치 필요.

**권장**: 방법 A (영어 텍스트). 캘리브레이션 도구는 개발자용이므로 영어로 충분함.

---

## 4. 다음 AI가 이어서 할 일 (순서대로)

| 순서 | 작업 | 확인 방법 |
|------|------|-----------|
| 1 | **OpenCV 한글 → 영어 교체** | `calibration_tool.py` 실행 시 텍스트가 정상 표시 |
| 2 | HSV 범위 튜닝 | 블록을 카메라 앞에 놓고 색깔 라벨이 정확히 표시되는지 확인 |
| 3 | 캘리브레이션 실행 | 6점 클릭 → `calibration.json` 생성 확인 |
| 4 | Mirobot Cartesian 명령 테스트 | 시리얼로 `M20 G90 G0 X200 Y0 Z80 A0 B0 C0 F1000` 전송 후 로봇 이동 확인 |
| 5 | Pick & Place 통합 실행 | `pick_place_demo.py` 실행, `p` 키로 수동 1회 실행 |

---

## 5. 핵심 설정값

### DroidCam
- 폰 IP: `192.168.0.63`
- 포트: `4747`
- 영상 URL: `http://192.168.0.63:4747/video`
- 사무실 백업 IP: `192.168.200.5`
- 사무실 백업 URL: `http://192.168.200.5:4747/video`
- 설정 위치: `vision/camera.py` 상단 `DEFAULT_PHONE_IP`, `DEFAULT_PORT`

### WireGuard VPN 주의사항
- AllowedIPs에 `192.168.200.0/24`가 있으면 Python 연결 불가
- pick & place 작업 시 해당 대역이 AllowedIPs에 없는지 확인 필요

### 로봇 시리얼
- 포트: `COM6` (`pick_place_demo.py` 상단 `SERIAL_PORT`)
- 보드레이트: `115200`

### 색깔별 목적지 (로봇 XY mm)
- `pick_place_demo.py` 상단 `PLACE_POSITIONS` 딕셔너리
- 현재 임시값 — 실제 로봇 작업공간에 맞게 조정 필요:
  ```python
  PLACE_POSITIONS = {
      "red":   (200.0,  100.0),
      "green": (200.0, -100.0),
      "blue":  (150.0,   0.0),
  }
  ```

### Pick & Place 높이값 (mm)
- `pick_place_demo.py` 상단
- `APPROACH_Z = 80` : 이동 시 안전 높이
- `PICK_Z = -50` : 블록 집는 높이
- `PLACE_Z = -40` : 블록 놓는 높이
- **실제 로봇+블록 높이에 맞게 반드시 튜닝 필요**

### 캘리브레이션 포인트
- `calibration_tool.py` 상단 `CALIB_ROBOT_POINTS` (6개)
- X=150/200, Y=-80/0/80 조합 — 실제 작업 공간에 맞게 수정 필요

---

## 6. HSV 색깔 인식 설정

`vision/detector.py` 상단 `HSV_RANGES`.
실제 카메라와 조명 환경에서 튜닝 필요.

```python
HSV_RANGES = {
    "red": [
        ((0, 80, 80), (10, 255, 255)),
        ((160, 80, 80), (180, 255, 255)),  # 빨강은 Hue 경계에 걸쳐 2개 범위 필요
    ],
    "green": [((35, 80, 80), (85, 255, 255))],
    "blue":  [((100, 80, 80), (140, 255, 255))],
}
```

튜닝 방법: `detector.draw_debug(frame, blocks)` 결과를 보면서
S, V 최솟값을 낮추거나 H 범위를 넓혀 인식률 개선.

---

## 7. Mirobot Cartesian 명령 미확인 사항

`pick_place_demo.py`의 `move_to()` 함수는 아래 Cartesian 명령을 사용한다:
```
M20 G90 G0 X{x} Y{y} Z{z} A0 B0 C0 F{speed}
```

**Mirobot 펌웨어가 이 형식을 지원하는지 아직 테스트하지 않았다.**
지원하지 않으면 `pick_place_demo.py`의 `move_to()` 함수를 관절 명령으로 교체:
- 단순 대안: `J1 = atan2(y, x)`로 베이스 회전, 나머지 관절 고정값 사용

---

## 8. 설치된 패키지

```
opencv-python == 4.13.0.92
numpy         == 2.4.2
pyserial      == 3.5
```

---

## 9. 관련 파일 (이 작업과 무관, 나중에 다룰 것)

- `mirobot_gateway.py` : Modbus 서버 + 시리얼 게이트웨이. Flask REST API는 현재 제거된 상태. Navis 에이전트 연동 시 재추가 예정.
- `main.py` : asyncio 기반 전체 게이트웨이 (LLM 연동 포함)
- `PRD.md` : 전체 시스템 설계 문서
