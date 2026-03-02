"""
llm_controller.py
-----------------
LLM(Claude / OpenAI) 기반 자연어 → 로봇 제어 명령 변환 모듈.

## 처리 흐름
  텍스트 명령
    → LLM API (Claude claude-opus-4-6 또는 GPT-4o)
    → Function Calling / Tool Use
    → MirobotJointCommand
    → Mirobot G-code 전송

## Claude Tool Use 예시
  입력: "수평으로 오른쪽 90도로 움직여"
  출력: {
    "function": "move_joints",
    "arguments": {
      "j1": 90.0,   ← 베이스 회전 90도
      "j2": 0.0,
      "j3": 0.0,
      "j4": 0.0,
      "j5": 0.0,
      "j6": 0.0,
      "speed": 1500,
      "reasoning": "베이스(J1)를 90도 회전하여 수평 오른쪽 이동"
    }
  }
"""

import asyncio
import json
import logging
import time
from dataclasses import dataclass, field
from enum import Enum
from typing import Optional, Callable, Awaitable

logger = logging.getLogger(__name__)


# ────────────────────────────────────────────────
# 데이터 모델
# ────────────────────────────────────────────────

class LLMProvider(str, Enum):
    ANTHROPIC = "anthropic"
    OPENAI    = "openai"


@dataclass
class JointCommand:
    """LLM이 생성한 관절 제어 명령."""
    j1: float = 0.0
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    j5: float = 0.0
    j6: float = 0.0
    gripper: Optional[float] = None   # None = 현재 위치 유지
    speed: int = 1500                  # mm/s
    reasoning: str = ""               # LLM의 동작 근거 설명
    raw_input: str = ""               # 원본 텍스트 명령
    created_at: float = field(default_factory=time.time)

    def is_safe(self, limits: Optional[dict] = None) -> tuple[bool, str]:
        """
        관절 한계 검사.
        Returns: (is_safe, reason_if_unsafe)
        """
        default_limits = {
            'j1': (-180, 180), 'j2': (-90, 90),  'j3': (-120, 120),
            'j4': (-180, 180), 'j5': (-90, 90),  'j6': (-180, 180),
        }
        lim = limits or default_limits

        for joint_name, (mn, mx) in lim.items():
            val = getattr(self, joint_name)
            if not (mn <= val <= mx):
                return False, f"{joint_name}={val:.1f}° is out of limit [{mn}, {mx}]"

        if self.speed > 2000:
            return False, f"Speed {self.speed} exceeds max 2000 mm/s"

        return True, ""


@dataclass
class LLMResponse:
    """LLM API 응답 컨테이너."""
    command: Optional[JointCommand] = None
    raw_response: str = ""
    error: Optional[str] = None
    latency_ms: float = 0.0
    provider: str = ""
    model: str = ""


# ────────────────────────────────────────────────
# Tool / Function 정의
# ────────────────────────────────────────────────

# Claude Tool Use 정의 (anthropic SDK)
CLAUDE_TOOLS = [
    {
        "name": "move_joints",
        "description": (
            "Mirobot 6축 로봇팔의 관절을 지정된 각도로 이동합니다. "
            "각도는 절대값(degrees) 기준입니다."
        ),
        "input_schema": {
            "type": "object",
            "properties": {
                "j1": {"type": "number", "description": "베이스 회전 각도 (-180~180도)"},
                "j2": {"type": "number", "description": "어깨 각도 (-90~90도)"},
                "j3": {"type": "number", "description": "팔꿈치 각도 (-120~120도)"},
                "j4": {"type": "number", "description": "전완 회전 각도 (-180~180도)"},
                "j5": {"type": "number", "description": "손목 각도 (-90~90도)"},
                "j6": {"type": "number", "description": "손 회전 각도 (-180~180도)"},
                "speed": {"type": "integer", "description": "이동 속도 mm/s (100~2000)", "default": 1500},
                "reasoning": {"type": "string", "description": "이 관절 값을 선택한 이유"},
            },
            "required": ["j1", "j2", "j3", "j4", "j5", "j6", "reasoning"],
        },
    },
    {
        "name": "control_gripper",
        "description": "그리퍼 개폐를 제어합니다.",
        "input_schema": {
            "type": "object",
            "properties": {
                "position": {
                    "type": "number",
                    "description": "그리퍼 열림 크기 (0=완전 닫힘, 35=완전 개방, mm)",
                },
                "reasoning": {"type": "string"},
            },
            "required": ["position", "reasoning"],
        },
    },
    {
        "name": "move_home",
        "description": "로봇을 홈 포지션(모든 관절 0도)으로 이동합니다.",
        "input_schema": {
            "type": "object",
            "properties": {
                "speed": {"type": "integer", "default": 1000},
            },
        },
    },
]

# OpenAI Function Calling 정의
OPENAI_FUNCTIONS = [
    {
        "type": "function",
        "function": {
            "name": "move_joints",
            "description": "Mirobot 6축 로봇팔 관절 제어",
            "parameters": {
                "type": "object",
                "properties": {
                    "j1": {"type": "number", "description": "베이스 회전 (-180~180)"},
                    "j2": {"type": "number", "description": "어깨 (-90~90)"},
                    "j3": {"type": "number", "description": "팔꿈치 (-120~120)"},
                    "j4": {"type": "number", "description": "전완 회전 (-180~180)"},
                    "j5": {"type": "number", "description": "손목 (-90~90)"},
                    "j6": {"type": "number", "description": "손 회전 (-180~180)"},
                    "speed": {"type": "integer", "default": 1500},
                    "reasoning": {"type": "string"},
                },
                "required": ["j1", "j2", "j3", "j4", "j5", "j6", "reasoning"],
            },
        },
    },
]

SYSTEM_PROMPT = """당신은 Mirobot 6축 로봇팔을 제어하는 전문 AI입니다.
사용자의 자연어 명령을 받아 정확한 관절 제어 명령으로 변환합니다.

Mirobot 관절 정보:
- J1 (베이스): -180~180도, 수평 회전 담당
- J2 (어깨):  -90~90도, 상하 움직임
- J3 (팔꿈치): -120~120도, 팔꿈치 굽힘/펼침
- J4 (전완):  -180~180도, 전완부 회전
- J5 (손목):  -90~90도, 손목 굽힘
- J6 (손):    -180~180도, 손 회전

항상 move_joints 도구를 사용하여 응답하세요.
안전을 최우선으로, 관절 한계를 절대 초과하지 마세요."""


# ────────────────────────────────────────────────
# LLM Controller
# ────────────────────────────────────────────────

class LLMController:
    """
    Claude 또는 OpenAI를 사용하여 자연어 명령을 관절 제어로 변환.

    사용 예시:
        controller = LLMController(provider="anthropic", api_key="sk-ant-...")
        response = await controller.process_command("오른쪽으로 90도 회전해")
        if response.command:
            mirobot.send(build_move_command(**response.command.__dict__))
    """

    def __init__(
        self,
        provider: str = "anthropic",
        api_key: str = "",
        model: str = "",
        on_command: Optional[Callable[[JointCommand], Awaitable[None]]] = None,
    ):
        self.provider = LLMProvider(provider)
        self.api_key = api_key
        self.model = model or self._default_model()
        self.on_command = on_command
        self._client = None
        self._command_history: list[LLMResponse] = []

    def _default_model(self) -> str:
        if self.provider == LLMProvider.ANTHROPIC:
            return "claude-opus-4-6"
        return "gpt-4o"

    def _get_client(self):
        """LLM 클라이언트 지연 초기화 (lazy init)."""
        if self._client is not None:
            return self._client

        if self.provider == LLMProvider.ANTHROPIC:
            try:
                import anthropic
                self._client = anthropic.AsyncAnthropic(api_key=self.api_key)
                logger.info(f"Anthropic client initialized (model: {self.model})")
            except ImportError:
                raise RuntimeError("anthropic package not installed. Run: pip install anthropic")

        elif self.provider == LLMProvider.OPENAI:
            try:
                import openai
                self._client = openai.AsyncOpenAI(api_key=self.api_key)
                logger.info(f"OpenAI client initialized (model: {self.model})")
            except ImportError:
                raise RuntimeError("openai package not installed. Run: pip install openai")

        return self._client

    async def process_command(
        self,
        text: str,
        current_joints: Optional[dict] = None,
    ) -> LLMResponse:
        """
        자연어 텍스트 명령을 로봇 관절 명령으로 변환.

        Args:
            text: 사용자 텍스트 명령 (예: "수평으로 오른쪽 90도로 움직여")
            current_joints: 현재 관절 각도 (컨텍스트 제공용, 선택적)

        Returns:
            LLMResponse: 변환된 명령 및 메타데이터
        """
        start_time = time.time()
        client = self._get_client()

        # 현재 상태 컨텍스트 추가
        context = ""
        if current_joints:
            joint_str = ", ".join(f"J{i+1}={v:.1f}°" for i, v in enumerate(current_joints.values()))
            context = f"\n현재 로봇 자세: {joint_str}"

        user_message = text + context

        try:
            if self.provider == LLMProvider.ANTHROPIC:
                result = await self._call_anthropic(user_message)
            else:
                result = await self._call_openai(user_message)

            result.latency_ms = (time.time() - start_time) * 1000
            result.provider = self.provider.value
            result.model = self.model

            if result.command:
                result.command.raw_input = text
                # 안전 검사
                is_safe, reason = result.command.is_safe()
                if not is_safe:
                    logger.warning(f"LLM command rejected (safety): {reason}")
                    return LLMResponse(
                        error=f"Safety check failed: {reason}",
                        latency_ms=result.latency_ms,
                        provider=result.provider,
                        model=result.model,
                    )

                # 콜백 호출
                if self.on_command:
                    await self.on_command(result.command)

            self._command_history.append(result)
            logger.info(
                f"LLM command processed: '{text}' → J1={result.command.j1 if result.command else 'N/A'}° "
                f"(latency: {result.latency_ms:.0f}ms)"
            )
            return result

        except Exception as e:
            logger.error(f"LLM API error: {e}", exc_info=True)
            return LLMResponse(
                error=str(e),
                latency_ms=(time.time() - start_time) * 1000,
            )

    async def _call_anthropic(self, user_message: str) -> LLMResponse:
        """Claude API 호출 (Tool Use)."""
        import anthropic

        response = await self._client.messages.create(
            model=self.model,
            max_tokens=1024,
            temperature=0.1,
            system=SYSTEM_PROMPT,
            tools=CLAUDE_TOOLS,
            tool_choice={"type": "auto"},
            messages=[{"role": "user", "content": user_message}],
        )

        # Tool Use 응답 파싱
        for content_block in response.content:
            if content_block.type == "tool_use":
                tool_name = content_block.name
                args = content_block.input

                if tool_name == "move_joints":
                    cmd = JointCommand(
                        j1=float(args.get("j1", 0)),
                        j2=float(args.get("j2", 0)),
                        j3=float(args.get("j3", 0)),
                        j4=float(args.get("j4", 0)),
                        j5=float(args.get("j5", 0)),
                        j6=float(args.get("j6", 0)),
                        speed=int(args.get("speed", 1500)),
                        reasoning=str(args.get("reasoning", "")),
                    )
                    return LLMResponse(
                        command=cmd,
                        raw_response=json.dumps(args, ensure_ascii=False),
                    )

                elif tool_name == "move_home":
                    cmd = JointCommand(
                        j1=0, j2=0, j3=0, j4=0, j5=0, j6=0,
                        speed=int(args.get("speed", 1000)),
                        reasoning="홈 포지션으로 이동",
                    )
                    return LLMResponse(command=cmd, raw_response=str(args))

        # Tool Use 없이 텍스트만 응답한 경우
        text_response = " ".join(
            b.text for b in response.content
            if hasattr(b, 'text')
        )
        return LLMResponse(
            error="No tool call in response",
            raw_response=text_response,
        )

    async def _call_openai(self, user_message: str) -> LLMResponse:
        """OpenAI GPT API 호출 (Function Calling)."""
        response = await self._client.chat.completions.create(
            model=self.model,
            temperature=0.1,
            tools=OPENAI_FUNCTIONS,
            tool_choice="auto",
            messages=[
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user",   "content": user_message},
            ],
        )

        message = response.choices[0].message
        if message.tool_calls:
            tool_call = message.tool_calls[0]
            args = json.loads(tool_call.function.arguments)

            if tool_call.function.name == "move_joints":
                cmd = JointCommand(
                    j1=float(args.get("j1", 0)),
                    j2=float(args.get("j2", 0)),
                    j3=float(args.get("j3", 0)),
                    j4=float(args.get("j4", 0)),
                    j5=float(args.get("j5", 0)),
                    j6=float(args.get("j6", 0)),
                    speed=int(args.get("speed", 1500)),
                    reasoning=str(args.get("reasoning", "")),
                )
                return LLMResponse(
                    command=cmd,
                    raw_response=json.dumps(args, ensure_ascii=False),
                )

        return LLMResponse(
            error="No function call in response",
            raw_response=message.content or "",
        )

    def get_history(self, last_n: int = 10) -> list[LLMResponse]:
        """최근 N개 명령 이력 반환."""
        return self._command_history[-last_n:]
