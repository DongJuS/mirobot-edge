# PRD: Mirobot Edge Gateway
## Mirobot → Modbus TCP 게이트웨이 + LLM 자연어 제어 시스템

> **버전**: 1.0.0
> **작성일**: 2026-02-26
> **작성 방식**: 낙관론자 / 비관론자 / 결론 도출자 3인 에이전트 토론 기반 합의

---

## 목차

1. [배경 및 목적](#1-배경-및-목적)
2. [시스템 개요](#2-시스템-개요)
3. [아키텍처](#3-아키텍처)
4. [데이터 파이프라인](#4-데이터-파이프라인)
5. [Modbus 레지스터 맵](#5-modbus-레지스터-맵)
6. [LLM 제어 인터페이스](#6-llm-제어-인터페이스)
7. [안전 레이어](#7-안전-레이어)
8. [기술 스택 및 파일 구조](#8-기술-스택-및-파일-구조)
9. [기능 요구사항 (FR)](#9-기능-요구사항-fr)
10. [비기능 요구사항 (NFR)](#10-비기능-요구사항-nfr)
11. [리스크 레지스터](#11-리스크-레지스터)
12. [구현 로드맵](#12-구현-로드맵)
13. [에이전트 토론 요약](#13-에이전트-토론-요약)

---

## 1. 배경 및 목적

### 1.1 문제 정의

Mirobot(6축 로봇팔)은 ASCII 기반 GCode 프로토콜로 시리얼 통신을 하며, 관절 상태 데이터를 ASCII 문자열 형태로 반환한다. 이 데이터를 산업 표준 프로토콜인 **Modbus TCP**를 통해 Edge 서버가 실시간으로 수집하고 제어할 수 있는 게이트웨이가 필요하다.

또한, 전문 지식 없이도 자연어 텍스트 명령으로 로봇팔을 제어할 수 있는 **LLM 추론 제어** 레이어가 필요하다.

### 1.2 목적

| 목적 | 설명 |
|------|------|
| 데이터 수집 | Mirobot 관절 데이터를 실시간으로 수집해 Modbus 메모리에 저장 |
| 프로토콜 브리지 | ASCII/Serial ↔ Modbus TCP 변환 (게이트웨이) |
| 자연어 제어 | LLM 추론을 통한 텍스트 명령 → 로봇 동작 변환 |
| Edge 서버 연동 | 포트 5002 Modbus TCP Listen으로 외부 서버가 폴링 가능하게 함 |

### 1.3 범위

- **포함**: Windows 노트북(게이트웨이), Mirobot 시리얼 연결, Modbus TCP 서버, LLM 제어
- **제외**: Edge 서버 구현, 네트워크 인프라, 하드웨어 비상정지 회로 설계

---

## 2. 시스템 개요

### 2.1 역할 정의

```
┌─────────────────────────────────────────────────────────────────┐
│                      Windows 노트북 (게이트웨이)                 │
│                                                                 │
│  [Mirobot]──Serial──[Parser]──[Encoder]──[Modbus Memory]       │
│                                               ↑↓               │
│  [User Text]──[LLM Claude]──[Validator]──[GCode Sender]       │
│                                               ↑                │
│                                    [Modbus TCP :5002]          │
│                                               ↓                │
│                                      [Edge Server]             │
└─────────────────────────────────────────────────────────────────┘
```

### 2.2 주요 데이터 흐름

```
흐름 A (상태 수집):
  Mirobot ASCII → 파싱 → float 변환 → IEEE 754 인코딩 → Modbus Register

흐름 B (명령 제어):
  텍스트 명령 → Claude API → JSON 관절 각도 → 안전 검증 → GCode → Mirobot

흐름 C (외부 연동):
  Edge Server → Modbus TCP 폴링 → Holding Register 읽기 → 관절 상태 수신
```

---

## 3. 아키텍처

### 3.1 컴포넌트 다이어그램

```
┌──────────────────────────────────────────────────────────────────┐
│                    asyncio Event Loop (main thread)              │
│                                                                  │
│  ┌─────────────────┐  ┌──────────────────┐  ┌────────────────┐  │
│  │  ModbusTcpServer │  │  StateUpdateLoop  │  │  LLMCmdLoop   │  │
│  │  (port 5002)     │  │  (50ms 주기)      │  │  (stdin/API)  │  │
│  │  coroutine       │  │  coroutine        │  │  coroutine    │  │
│  └────────┬─────────┘  └────────┬──────────┘  └──────┬────────┘  │
│           │                     │                     │           │
│           │      asyncio.Queue[JointSnapshot]         │           │
│           └──────────────────┬──┘                     │           │
│                              │    asyncio.Queue[str]  │           │
│                              └────────────────────────┘           │
└──────────────────────────────┬───────────────────────────────────┘
                               │ run_coroutine_threadsafe
┌──────────────────────────────┴───────────────────────────────────┐
│                    serial-bridge Thread (daemon)                  │
│            pyserial blocking read/write (115200bps)              │
│            100ms 폴링: get_angle → parse → push to queue          │
└──────────────────────────────────────────────────────────────────┘
```

### 3.2 설계 원칙

| 원칙 | 내용 |
|------|------|
| **I/O 격리** | pyserial(blocking)은 전용 데몬 스레드에서 실행, asyncio와 Queue로 연결 |
| **단방향 상태 흐름** | 시리얼 스레드만 상태를 생성, asyncio만 상태를 소비 |
| **불변 스냅샷** | JointSnapshot은 frozen dataclass, 부분 업데이트 원천 차단 |
| **최신 상태 유지** | Queue maxsize=1, 오래된 값 폐기 → 항상 최신 상태만 Modbus에 반영 |
| **단일 소스 진실** | 관절 한계는 `config.yaml` 하나에서만 관리 |

---

## 4. 데이터 파이프라인

### 4.1 ASCII → Modbus 변환 상세

```
Step 1: 시리얼 수신 (serial_bridge.py)
  Raw bytes → .decode("ascii", errors="ignore") → 줄 단위 버퍼링

Step 2: ASCII 파싱 (mirobot_parser.py)
  입력: "ok J1:10.5,J2:-20.0,J3:30.2,J4:0.0,J5:45.0,J6:-10.0\r\n"
  출력: JointSnapshot(j1=10.5, j2=-20.0, j3=30.2, j4=0.0, j5=45.0, j6=-10.0)

  규칙:
  - 비ASCII 바이트 즉시 거부
  - fullmatch 정규식으로 포맷 엄격 검증
  - NaN/Inf 방어 검사
  - 파싱 실패 시 이전 상태 유지 + 실패 카운터 증가

Step 3: float → IEEE 754 인코딩 (encoder.py)
  float32 → struct.pack(">f") → 상위 16bit (HI) + 하위 16bit (LO)
  예: 45.5° → 0x4236, 0x0000

Step 4: Modbus 레지스터 갱신 (modbus/server.py)
  asyncio 이벤트 루프 내에서만 setValues() 호출
  6개 관절 × 2 레지스터 = 12개 holding register (address 0~11)
```

### 4.2 파서 구현

```python
import re
import math
from dataclasses import dataclass

JOINT_PATTERN = re.compile(
    r'^(?:ok\s+)?J1:(-?\d+\.?\d*),J2:(-?\d+\.?\d*),'
    r'J3:(-?\d+\.?\d*),J4:(-?\d+\.?\d*),'
    r'J5:(-?\d+\.?\d*),J6:(-?\d+\.?\d*)$'
)

@dataclass(frozen=True)
class JointSnapshot:
    j1: float
    j2: float
    j3: float
    j4: float
    j5: float
    j6: float

    def to_dict(self) -> dict[str, float]:
        return {f"j{i}": getattr(self, f"j{i}") for i in range(1, 7)}

def parse_joint_response(raw: str) -> JointSnapshot | None:
    raw = raw.strip()
    if not raw.isascii():
        return None
    m = JOINT_PATTERN.fullmatch(raw)
    if not m:
        return None
    try:
        values = [float(g) for g in m.groups()]
        if any(not math.isfinite(v) for v in values):
            return None
        return JointSnapshot(*values)
    except (ValueError, TypeError):
        return None
```

### 4.3 IEEE 754 인코딩 구현

```python
import struct

def float_to_registers(value: float) -> tuple[int, int]:
    """float32 → (HI_WORD, LO_WORD) big-endian"""
    packed = struct.pack(">f", value)
    hi = struct.unpack(">H", packed[0:2])[0]
    lo = struct.unpack(">H", packed[2:4])[0]
    return hi, lo

def registers_to_float(hi: int, lo: int) -> float:
    """역변환: (HI_WORD, LO_WORD) → float32"""
    return struct.unpack(">f", struct.pack(">HH", hi, lo))[0]

def snapshot_to_registers(snapshot: JointSnapshot) -> list[int]:
    """6개 관절 → 12개 레지스터 [j1_hi, j1_lo, j2_hi, j2_lo, ...]"""
    result = []
    for i in range(1, 7):
        hi, lo = float_to_registers(getattr(snapshot, f"j{i}"))
        result.extend([hi, lo])
    return result
```

---

## 5. Modbus 레지스터 맵

> **인코딩**: IEEE 754 float32, Big-Endian byte order, Big-Endian word order
> **검증 방법**: 클라이언트는 반드시 address 0의 MAGIC(0x4142)을 먼저 확인할 것

### 5.1 Holding Registers (Function Code 0x03 읽기 / 0x10 쓰기)

| 주소 (Dec) | 주소 (Hex) | 이름 | 타입 | 설명 |
|-----------|-----------|------|------|------|
| 0 | 0x0000 | MAGIC | UINT16 | 0x4142 고정 (클라이언트 바이트오더 검증용) |
| 1 | 0x0001 | VERSION | UINT16 | 레지스터 맵 버전 (현재 0x0001) |
| 2 | 0x0002 | J1_HI | UINT16 | J1 각도 float32 상위 16bit |
| 3 | 0x0003 | J1_LO | UINT16 | J1 각도 float32 하위 16bit |
| 4 | 0x0004 | J2_HI | UINT16 | J2 각도 float32 상위 16bit |
| 5 | 0x0005 | J2_LO | UINT16 | J2 각도 float32 하위 16bit |
| 6 | 0x0006 | J3_HI | UINT16 | J3 각도 float32 상위 16bit |
| 7 | 0x0007 | J3_LO | UINT16 | J3 각도 float32 하위 16bit |
| 8 | 0x0008 | J4_HI | UINT16 | J4 각도 float32 상위 16bit |
| 9 | 0x0009 | J4_LO | UINT16 | J4 각도 float32 하위 16bit |
| 10 | 0x000A | J5_HI | UINT16 | J5 각도 float32 상위 16bit |
| 11 | 0x000B | J5_LO | UINT16 | J5 각도 float32 하위 16bit |
| 12 | 0x000C | J6_HI | UINT16 | J6 각도 float32 상위 16bit |
| 13 | 0x000D | J6_LO | UINT16 | J6 각도 float32 하위 16bit |
| 14 | 0x000E | STATUS | UINT16 | 로봇 상태 비트필드 (아래 정의) |
| 15 | 0x000F | ERROR_CODE | UINT16 | 에러 코드 |
| 16 | 0x0010 | CMD_SEQ | UINT16 | 명령 시퀀스 번호 (LLM 명령마다 +1) |
| 17 | 0x0011 | HEARTBEAT | UINT16 | 1Hz 토글 (0↔1), 게이트웨이 생존 확인 |
| 18 | 0x0012 | PARSE_ERR_CNT | UINT16 | 누적 파싱 오류 횟수 |
| 19 | 0x0013 | TIMESTAMP_HI | UINT16 | 마지막 갱신 Unix 타임스탬프 상위 16bit |
| 20 | 0x0014 | TIMESTAMP_LO | UINT16 | 마지막 갱신 Unix 타임스탬프 하위 16bit |

### 5.2 STATUS 비트필드 (address 0x000E)

| 비트 | 이름 | 설명 |
|------|------|------|
| 0 | ROBOT_CONNECTED | 1 = 시리얼 연결됨 |
| 1 | ROBOT_MOVING | 1 = 이동 중 |
| 2 | ROBOT_HOMED | 1 = 홈 포지션 완료 |
| 3 | LLM_PROCESSING | 1 = Claude 추론 처리 중 |
| 4 | SAFETY_VIOLATION | 1 = 안전 범위 초과 감지됨 |
| 5 | MODBUS_READY | 1 = Modbus 서버 활성 |
| 6 | PARSE_STALE | 1 = 연속 5회 이상 파싱 실패 (오래된 데이터) |
| 7~15 | RESERVED | 0 고정 |

### 5.3 Coil Registers (Function Code 0x01 읽기 / 0x05 쓰기)

| 주소 | 이름 | 설명 |
|------|------|------|
| 0x0000 | CMD_STOP | 1로 쓰면 즉시 정지 명령 전송 |
| 0x0001 | CMD_HOME | 1로 쓰면 홈 복귀 명령 전송 |
| 0x0002 | LLM_ENABLE | 0이면 LLM 명령 처리 비활성 (안전 잠금) |

### 5.4 Edge 클라이언트 읽기 예시 (Python)

```python
from pymodbus.client import ModbusTcpClient
import struct

client = ModbusTcpClient("192.168.x.x", port=5002)
client.connect()

# 1. 바이트오더 검증
magic = client.read_holding_registers(0, 1).registers[0]
assert magic == 0x4142, f"Byte order mismatch: got {hex(magic)}"

# 2. 관절 상태 읽기 (address 2~13, 12개 레지스터)
result = client.read_holding_registers(2, 12)
regs = result.registers

joints = {}
for i, name in enumerate(["j1", "j2", "j3", "j4", "j5", "j6"]):
    hi, lo = regs[i*2], regs[i*2+1]
    packed = struct.pack(">HH", hi, lo)
    joints[name] = struct.unpack(">f", packed)[0]

print(joints)
# {'j1': 10.5, 'j2': -20.0, 'j3': 30.2, 'j4': 0.0, 'j5': 45.0, 'j6': -10.0}
```

---

## 6. LLM 제어 인터페이스

### 6.1 개요

자연어 텍스트 명령을 Claude API(claude-sonnet-4-6)로 전송해 관절 각도 JSON을 반환받고, 안전 검증 후 Mirobot에 GCode로 전송한다.

```
텍스트 입력 → Claude API → JSON 파싱 → SafetyValidator → GCode 생성 → 시리얼 전송
                                           ↓ 실패
                                       명령 거부 + 로깅
```

### 6.2 시스템 프롬프트 설계

```python
# llm/prompt_templates.py
# 주의: JOINT_LIMITS는 반드시 config.yaml에서 동적으로 읽어 주입할 것
# (하드코딩 금지 - 한계값 변경 시 자동 반영되어야 함)

def build_system_prompt(joint_limits: dict) -> str:
    limits_str = "\n".join(
        f"  - J{i+1}: {lim['min']}° ~ {lim['max']}°"
        for i, lim in enumerate(joint_limits.values())
    )
    return f"""You are a Mirobot 6-axis robotic arm motion controller.
Convert natural language commands into precise joint angles.

## Robot Joint Limits
{limits_str}

## Rules
1. Respond with ONLY valid JSON. No text outside JSON.
2. ALL angles MUST be within the specified limits (absolute position).
3. Maximum change per command: 30 degrees per joint.
4. If the command is unsafe, ambiguous, or impossible, set "safe": false.
5. "speed" is a percentage (1~100). Default: 50.

## Output Format
{{
  "safe": true,
  "joints": {{
    "j1": 0.0, "j2": 0.0, "j3": 0.0,
    "j4": 0.0, "j5": 0.0, "j6": 0.0
  }},
  "speed": 50,
  "reason": "optional explanation"
}}"""

def build_user_prompt(command: str, current: JointSnapshot) -> str:
    state_str = ", ".join(
        f"J{i+1}={getattr(current, f'j{i+1}'):.1f}°"
        for i in range(6)
    )
    return f"Current position: {state_str}\nCommand: {command}"
```

### 6.3 Claude 클라이언트 (Tool Use 방식 권장)

> **낙관론자 에이전트 권장**: Claude의 **Tool Use(Function Calling)** 를 사용하면
> 일반 텍스트 JSON 파싱보다 구조화 출력을 훨씬 안정적으로 강제할 수 있다.

```python
# llm/claude_client.py
import asyncio
import anthropic
from llm.prompt_templates import build_system_prompt, build_user_prompt
from robot.mirobot_parser import JointSnapshot

# Tool 스키마 정의 - Claude가 반드시 이 구조로 출력
MOVE_JOINTS_TOOL = {
    "name": "move_joints",
    "description": "Move Mirobot joints to specified absolute angles",
    "input_schema": {
        "type": "object",
        "properties": {
            "j1": {"type": "number", "description": "Joint 1 angle (degrees)"},
            "j2": {"type": "number", "description": "Joint 2 angle (degrees)"},
            "j3": {"type": "number", "description": "Joint 3 angle (degrees)"},
            "j4": {"type": "number", "description": "Joint 4 angle (degrees)"},
            "j5": {"type": "number", "description": "Joint 5 angle (degrees)"},
            "j6": {"type": "number", "description": "Joint 6 angle (degrees)"},
            "speed": {"type": "integer", "minimum": 1, "maximum": 100},
            "reasoning": {"type": "string", "description": "Explanation of motion"}
        },
        "required": ["j1", "j2", "j3", "j4", "j5", "j6", "speed"]
    }
}

class ClaudeClient:
    def __init__(self, api_key: str, joint_limits: dict, model: str = "claude-sonnet-4-6"):
        self._client = anthropic.Anthropic(api_key=api_key)
        self._model = model
        self._system_prompt = build_system_prompt(joint_limits)

    async def process_command(
        self,
        command: str,
        current: JointSnapshot
    ) -> dict:
        """
        Tool Use 방식으로 구조화 출력 강제.
        Returns:
            {"safe": bool, "joints": {j1..j6}, "speed": int, "reason": str}
        """
        user_prompt = build_user_prompt(command, current)

        # Claude API는 동기 SDK → 스레드 풀에서 실행
        response = await asyncio.get_event_loop().run_in_executor(
            None,
            lambda: self._client.messages.create(
                model=self._model,
                max_tokens=512,
                temperature=0.1,
                system=self._system_prompt,
                tools=[MOVE_JOINTS_TOOL],
                tool_choice={"type": "auto"},
                messages=[{"role": "user", "content": user_prompt}]
            )
        )

        # Tool Use 응답 파싱
        for block in response.content:
            if block.type == "tool_use" and block.name == "move_joints":
                inp = block.input
                return {
                    "safe": True,
                    "joints": {f"j{i}": inp[f"j{i}"] for i in range(1, 7)},
                    "speed": inp.get("speed", 50),
                    "reason": inp.get("reasoning", "")
                }

        # Tool이 호출되지 않은 경우 (안전하지 않다고 판단한 경우)
        text = next(
            (b.text for b in response.content if hasattr(b, "text")), ""
        )
        return {"safe": False, "joints": {}, "speed": 0, "reason": text[:200]}
```

### 6.4 명령 예시

| 입력 텍스트 | LLM 해석 | 생성 GCode |
|------------|---------|-----------|
| "수평으로 오른쪽 90도로 움직여" | j1=+90.0, 나머지 유지 | `M21 G90 G0 F50 X90.0 Y{cur_j2} ...` |
| "원래 자리로 돌아와" | 모든 관절 0.0° | `M21 G90 G0 F30 X0 Y0 Z0 A0 B0 C0` |
| "천천히 위로 들어올려" | j2 증가, speed=30 | `M21 G90 G0 F30 X{cur} Y{+30} ...` |
| "폭발해" | safe=false | 거부, 로그 출력 |

---

## 7. 안전 레이어

### 7.1 다중 안전 방어선

```
방어선 1 (소프트웨어): LLM 시스템 프롬프트에 한계값 명시
방어선 2 (소프트웨어): SafetyValidator - 범위 초과 및 델타 초과 거부
방어선 3 (소프트웨어): Coil LLM_ENABLE=0으로 원격 비활성화 가능
방어선 4 (하드웨어): 물리적 비상정지 버튼 (필수, 소프트웨어 외부)
                       → 이 PRD 범위 외, 반드시 별도 구현 필요
```

> ⚠️ **중요**: LLM → Modbus → 로봇 경로의 최악 지연은 ~10초입니다.
> **소프트웨어만으로 즉각적 비상정지가 불가능합니다.**
> 물리적 하드웨어 비상정지 회로는 이 시스템의 필수 전제 조건입니다.

### 7.2 관절 한계 (config.yaml에서 단일 관리)

```yaml
# config.yaml
mirobot:
  joint_limits:
    j1: { min: -160.0, max: 160.0 }
    j2: { min: -30.0,  max: 90.0  }
    j3: { min: -80.0,  max: 80.0  }
    j4: { min: -160.0, max: 160.0 }
    j5: { min: -80.0,  max: 90.0  }
    j6: { min: -160.0, max: 160.0 }
  safety:
    max_delta_per_command: 30.0   # 명령당 최대 각도 변화
    parse_stale_threshold: 5      # 연속 파싱 실패 임계값
```

### 7.3 SafetyValidator 구현

```python
# robot/safety.py
from dataclasses import dataclass
from robot.mirobot_parser import JointSnapshot

@dataclass
class SafetyViolation:
    joint: str
    value: float
    reason: str

class SafetyValidator:
    def __init__(self, limits: dict, max_delta: float = 30.0):
        self._limits = limits
        self._max_delta = max_delta

    def validate(
        self,
        target: dict[str, float],
        current: JointSnapshot | None = None
    ) -> list[SafetyViolation]:
        violations = []

        for joint, limit in self._limits.items():
            value = target.get(joint, 0.0)
            min_v, max_v = limit["min"], limit["max"]

            # 절대 범위 초과
            if not (min_v <= value <= max_v):
                violations.append(SafetyViolation(
                    joint=joint, value=value,
                    reason=f"{joint}={value:.1f}° exceeds [{min_v}, {max_v}]"
                ))

            # 델타 초과 (현재 상태 있을 때)
            if current is not None:
                cur_val = getattr(current, joint, 0.0)
                delta = abs(value - cur_val)
                if delta > self._max_delta:
                    violations.append(SafetyViolation(
                        joint=joint, value=value,
                        reason=f"{joint} delta={delta:.1f}° exceeds max {self._max_delta}°"
                    ))

        return violations
```

---

## 8. 기술 스택 및 파일 구조

### 8.1 기술 스택

| 패키지 | 버전 | 역할 |
|--------|------|------|
| `pymodbus` | 3.6.x | Modbus TCP 서버 (AsyncModbusTcpServer) |
| `pyserial` | 3.5.x | 시리얼 통신 (blocking, 전용 스레드) |
| `anthropic` | 0.25.x | Claude API SDK |
| `pyyaml` | 6.x | config.yaml 로드 |
| `python-dotenv` | 1.x | .env 환경변수 |
| `asyncio` | stdlib | 메인 이벤트 루프 |
| `threading` | stdlib | 시리얼 브리지 격리 |
| `structlog` | 24.x | 구조화 로깅 |

> **주의**: Mirobot Python SDK는 requirements.txt에 반드시 버전 고정 후 추가할 것.
> 직접 구현 시 `robot/mirobot_adapter.py`에 인터페이스를 추상화할 것.

### 8.2 파일 구조

```
mirobot-edge/
├── main.py                    # 진입점: asyncio 이벤트 루프 조율
├── config.py                  # Config 클래스 (config.yaml + .env 로드)
├── config.yaml                # 단일 소스 진실: 관절 한계, 포트, 모델명
├── .env                       # 시크릿 (API 키 등) - .gitignore 필수
├── .env.example               # .env 템플릿 (값 없음)
├── requirements.txt           # 의존성 고정
├── robot/
│   ├── __init__.py
│   ├── serial_bridge.py       # pyserial 전용 스레드 래퍼
│   ├── mirobot_parser.py      # ASCII 파싱 → JointSnapshot
│   ├── mirobot_adapter.py     # Mirobot SDK 추상화 인터페이스
│   └── safety.py              # 관절 범위 + 델타 검증
├── modbus/
│   ├── __init__.py
│   ├── server.py              # pymodbus AsyncModbusTcpServer
│   ├── register_map.py        # 레지스터 주소 상수 (MAGIC, J1_HI, ...)
│   └── encoder.py             # float ↔ 2×UINT16 IEEE 754 변환
├── llm/
│   ├── __init__.py
│   ├── claude_client.py       # Anthropic SDK 비동기 래퍼
│   └── prompt_templates.py    # 시스템/유저 프롬프트 (config 기반 동적 생성)
└── tests/
    ├── test_encoder.py        # float ↔ register 왕복 변환 테스트
    ├── test_parser.py         # 정상/비정상 ASCII 파싱 테스트
    ├── test_safety.py         # 범위 초과 / 델타 초과 테스트
    └── test_modbus_client.py  # 실제 서버 연동 통합 테스트
```

### 8.3 설정 파일

```yaml
# config.yaml
server:
  host: "0.0.0.0"
  port: 5002

serial:
  port: "COM3"          # 환경변수 MIROBOT_PORT로 오버라이드 가능
  baudrate: 115200
  timeout: 1.0
  poll_interval_ms: 100

mirobot:
  joint_limits:
    j1: { min: -160.0, max: 160.0 }
    j2: { min: -30.0,  max: 90.0  }
    j3: { min: -80.0,  max: 80.0  }
    j4: { min: -160.0, max: 160.0 }
    j5: { min: -80.0,  max: 90.0  }
    j6: { min: -160.0, max: 160.0 }
  safety:
    max_delta_per_command: 30.0
    parse_stale_threshold: 5

llm:
  model: "claude-sonnet-4-6"
  max_tokens: 512
  temperature: 0.1
```

```bash
# .env (절대 git 커밋 금지)
ANTHROPIC_API_KEY=sk-ant-...
MIROBOT_PORT=COM3          # config.yaml 오버라이드용
```

---

## 9. 기능 요구사항 (FR)

| ID | 우선순위 | 요구사항 |
|----|---------|---------|
| FR-01 | Must | 시리얼 포트에서 Mirobot ASCII 관절 데이터를 100ms 이하 주기로 수신한다 |
| FR-02 | Must | 수신한 ASCII를 파싱해 6개 관절 float 값으로 변환한다. 실패 시 이전 유효 상태를 유지하고 오류 카운터를 증가시킨다 |
| FR-03 | Must | float 관절 값을 IEEE 754 big-endian 방식으로 holding register에 인코딩한다 |
| FR-04 | Must | 포트 5002에서 Modbus TCP 서버를 Listen 상태로 유지한다 |
| FR-05 | Must | Edge 서버의 FC03 요청에 현재 관절 상태를 응답한다 |
| FR-06 | Must | STATUS / HEARTBEAT / PARSE_ERR_CNT 레지스터를 실시간으로 갱신한다 |
| FR-07 | Should | 텍스트 명령을 Claude API에 전송해 관절 각도 JSON을 받는다 |
| FR-08 | Should | LLM 응답의 관절 값을 SafetyValidator로 검증하고, 실패 시 거부한다 |
| FR-09 | Should | 검증 통과한 관절 값을 GCode로 변환해 시리얼로 전송한다 |
| FR-10 | Should | Coil CMD_STOP (0x0000)을 1로 쓰면 즉시 정지 GCode를 전송한다 |
| FR-11 | Could | 시리얼 연결 끊김 시 자동 재연결을 시도한다 (VID/PID 기반 포트 탐색) |
| FR-12 | Could | 관절 이동 궤적을 CSV로 기록한다 |

---

## 10. 비기능 요구사항 (NFR)

| ID | 항목 | 목표 | 비고 |
|----|------|------|------|
| NFR-01 | 상태 수집 지연 | < 200ms (ASCII 수신 → Modbus 레지스터 갱신) | LLM 명령 경로는 별도 (최대 ~10초) |
| NFR-02 | 연속 운전 | 24시간 비정상 종료 0회 | Windows Update 자동 재시작 비활성화 필요 |
| NFR-03 | 파싱 정확도 | 오류 프레임 < 0.1% | 정규식 fullmatch + NaN 방어 |
| NFR-04 | Modbus 보안 | 방화벽에서 Edge 서버 IP만 허용 (필수) | 인증 없는 프로토콜 보완 |
| NFR-05 | 플로트 정밀도 | ±0.001° 이상 | IEEE 754 float32 정밀도 보장 |
| NFR-06 | 운영 환경 | Windows 10/11, Python 3.11+ | asyncio ProactorEventLoop 호환 확인 |

---

## 11. 리스크 레지스터

> 비관론자 에이전트 분석 기반. 발생 확률(H/M/L), 영향도(H/M/L) 순.

| ID | 리스크 | 확률 | 영향 | 완화 방법 |
|----|--------|------|------|----------|
| R-01 | **즉시 필수** 레지스터 맵을 단일 소스로 통일하지 않으면 Edge 연동 전체 실패 | H | H | config.yaml만 수정, PRD는 자동 참조 구조로 설계 |
| R-02 | **즉시 필수** LLM 경로 비상정지 최대 10초 지연 (물리적 한계) | H | H | 하드웨어 비상정지 회로 별도 구현 (소프트웨어로 해결 불가) |
| R-03 | **즉시 필수** .env 파일 OneDrive/git에 노출 | M | H | `.gitignore`에 `.env` 추가, OneDrive 제외 경로에 저장 |
| R-04 | ASCII 파싱 침묵 실패 (오래된 데이터 전송) | M | H | PARSE_STALE 비트 + 연속 실패 카운터 노출 |
| R-05 | Windows COM 포트 소실 (USB 절전, 포트 번호 변경) | M | H | VID/PID 기반 포트 자동 탐색 + USB 절전 비활성화 스크립트 |
| R-06 | LLM 온도 0.1에서도 다른 해석 가능 (absolute vs relative) | M | H | 시스템 프롬프트에 "absolute position only" 명시, Pydantic 스키마 검증 |
| R-07 | 동시성 레이스 컨디션 (혼합 상태 Modbus 전송) | M | M | frozen dataclass 스냅샷 + 원자적 포인터 교체 |
| R-08 | Modbus TCP 무인증 (전체 네트워크 노출 시) | H | H | Windows 방화벽 배포 스크립트에 포함 (Edge IP만 허용) |
| R-09 | Windows Update 강제 재시작 (NFR-02 위반) | H | M | Active Hours 설정 + 운영 안내 문서 |
| R-10 | pymodbus 3.x asyncio API 변경 (인터넷 예제 대부분 2.x 기준) | M | M | `StartAsyncTcpServer` 사용, 2.x 코드 일절 사용 금지 |
| R-11 | Mirobot SDK 버전 미정 (requirements.txt 누락) | H | H | Phase 0에서 SDK 설치/버전 고정 최우선 처리 |

---

## 12. 구현 로드맵

### Phase 0 - 환경 설정 (착수 전 필수, ~1일)

```
[ ] Python 3.11+ 가상환경 생성 (.venv)
[ ] requirements.txt 설치 및 Mirobot SDK 버전 확인 후 추가
[ ] .gitignore에 .env 추가
[ ] Windows USB 절전 비활성화 스크립트 실행
[ ] Windows Defender 제외 경로 등록
[ ] 방화벽 규칙 스크립트 작성 (Edge 서버 IP 허용)
```

### Phase 1 - 기반 파이프라인 (~1~2주)

```
목표: 시리얼 수신 → Modbus 레지스터 갱신 동작 확인

[ ] config.py + config.yaml 구현
[ ] modbus/encoder.py + 단위 테스트 (왕복 변환 검증)
[ ] robot/mirobot_parser.py + 단위 테스트 (정상/비정상 케이스)
[ ] robot/serial_bridge.py (전용 스레드 + asyncio Queue 브리지)
[ ] modbus/server.py (AsyncModbusTcpServer, MAGIC 레지스터 포함)
[ ] main.py 기본 파이프라인: serial → parse → modbus
[ ] 검증: Modbus Poll 툴로 레지스터 0x0000=0x4142 및 관절값 확인
```

### Phase 2 - LLM 통합 (~2~3주)

```
목표: 자연어 명령 → 로봇 동작

[ ] robot/safety.py + 단위 테스트
[ ] llm/prompt_templates.py (config.yaml에서 한계값 동적 주입)
[ ] llm/claude_client.py (Pydantic 스키마 검증 포함)
[ ] main.py에 llm_command_loop 추가
[ ] 검증: "왼쪽으로 45도 회전" → 로봇 동작 확인
[ ] 검증: 범위 초과 명령 거부 확인
```

### Phase 3 - 강화 및 운영 (~3~4주)

```
목표: 프로덕션 안정성

[ ] STATUS/HEARTBEAT 레지스터 자동 갱신
[ ] Coil CMD_STOP/CMD_HOME 수신 처리
[ ] 시리얼 재연결 로직 (VID/PID 기반 포트 자동 탐색)
[ ] structlog 구조화 로깅 (JSON, 파일 로테이션)
[ ] PARSE_ERR_CNT / PARSE_STALE 노출
[ ] 통합 테스트 스위트
[ ] 배포 가이드 문서 (Windows 설정 포함)
```

---

## 13. 에이전트 토론 요약

> 이 PRD는 3명의 에이전트 토론을 통해 도출되었다.

### 낙관론자의 주장
- Python asyncio + pymodbus 3.6으로 이 시스템은 **완전히 구현 가능**하다
- Claude API의 **Tool Use** 기능을 활용하면 구조화 출력이 보장돼 파싱 실패 가능성을 최소화할 수 있다
- `demo_simulate.py`로 실제 Mirobot 없이도 전체 파이프라인을 즉시 검증 가능하다
- Phase 1은 2주 안에 MVP를 만들 수 있다
- Modbus TCP는 Edge 서버 연동에 검증된 가장 단순한 방법이다

### 비관론자의 주장
- **LLM 명령 경로의 최대 10초 지연**은 물리적 안전을 위협한다 → 하드웨어 비상정지 필수
- Windows는 실시간 OS가 아니다 → 타이밍 보장 불가, Defender/Update 등 환경 노이즈 존재
- Modbus TCP는 인증이 없다 → 방화벽 없이 배포 시 무단 제어 가능
- LLM 온도 0.1이어도 결정론적이지 않다 → 출력 스키마 강제 검증 필수

### 결론 도출자의 합의
- **asyncio + 시리얼 전용 스레드** 구조가 Windows에서 가장 안정적인 방법이다
- **IEEE 754 float32 big-endian HI/LO 방식**을 레지스터 맵의 단일 표준으로 확정한다
- **LLM 온도는 0.1**로 고정하되 Pydantic 스키마로 출력을 강제 검증한다
- **안전 레이어는 소프트웨어 3중 + 하드웨어 1중**으로 구성한다
- **모든 설정값은 config.yaml 단일 소스**에서 관리한다 (LLM 프롬프트 포함)
- Phase 0(환경 설정)을 Sprint 1 전에 완전히 해결해야 Sprint 1 진행이 가능하다

---

*Generated by 3-agent debate: Optimist × Pessimist × Arbitrator*
*Based on: pymodbus 3.6.x, anthropic SDK, Python 3.11+, Windows 11*
