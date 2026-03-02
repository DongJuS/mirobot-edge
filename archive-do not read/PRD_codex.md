# PRD_codex.md

## 1. 문서 정보
- 문서명: Mirobot Edge Gateway + LLM Command PRD
- 버전: v0.1
- 작성일: 2026-02-26
- 대상 환경: Windows Notebook (Gateway), Edge Server (Modbus Client)

## 2. 목표
- Mirobot 관절 ASCII 문자열 데이터를 수신하고 파싱한다.
- Mirobot 라이브러리의 정수/실수 변환 유틸을 활용해 표준 타입으로 변환한다.
- Modbus TCP 권장 포맷(16-bit register 기반)으로 매핑한다.
- 게이트웨이(이 노트북) 메모리에 최신 상태를 유지한다.
- Modbus TCP 서버를 `0.0.0.0:5002`에서 Listen 상태로 운영해 Edge 서버가 읽을 수 있게 한다.
- 텍스트 명령을 LLM으로 추론해 로봇팔이 실제 동작하도록 제어한다.

## 3. 범위
### In Scope
- 관절 상태 수집/파싱/타입 변환
- Modbus TCP Server 구축
- Holding/Input register 맵 정의
- 메모리 기반 상태 저장소
- LLM 기반 자연어 명령 -> 구조화 명령 -> 안전검증 -> 로봇 명령 실행
- 로깅/에러처리/기본 모니터링

### Out of Scope (초기)
- 영구 DB 저장(장기 히스토리)
- 복수 로봇 동시 제어
- 고급 UI 대시보드

## 4. 이해관계자 및 에이전트 구성
- Agent A (낙관자, Builder): 빠른 MVP 구현, 통합 우선
- Agent B (비관자, Risk Reviewer): 안전, 장애, 오동작, 보안 리스크 검토
- Agent C (결론자, Decider): 출시 가능한 현실안 확정

## 5. 시스템 개요
1. `Mirobot IO Adapter`
- Mirobot에서 ASCII 관절 데이터 수신 (Serial/TCP/SDK callback)

2. `Parser & Converter`
- ASCII 문자열 파싱
- Mirobot SDK 변환 유틸(정수/실수) 적용
- 내부 표준 스키마(`JointState`) 생성

3. `Modbus Mapper`
- 표준 스키마를 Modbus register map으로 인코딩
- float32는 2개 register 사용 (IEEE754)

4. `In-memory State Store`
- 최신 joint, status, timestamp 저장
- Modbus 서버가 동일 메모리를 참조

5. `Modbus TCP Server`
- `0.0.0.0:5002` Listen
- Edge 서버가 polling/read

6. `LLM Command Orchestrator`
- 자연어 명령 입력
- LLM 함수호출 기반 구조화(JSON) 출력
- 안전 규칙 검증 후 Mirobot 제어 API 실행

## 6. 데이터 흐름
1. Mirobot ASCII 수신
2. 파싱 (토큰화/정규식/프레임 체크)
3. 숫자 변환 (SDK 유틸)
4. 유효성 검증 (범위, NaN, timeout)
5. 메모리 상태 업데이트
6. Modbus register 동기화
7. Edge 서버가 5002 포트로 읽기

LLM 제어 경로:
1. 사용자 텍스트 입력
2. LLM -> 구조화 명령(JSON)
3. Safety Guard(관절 범위, 속도, 충돌 정책)
4. Mirobot SDK 호출
5. 결과 상태를 다시 파싱/Modbus에 반영

## 7. 기능 요구사항 (Functional Requirements)
- FR-01: Gateway는 ASCII 관절 데이터를 100ms~500ms 주기로 수신 가능해야 한다.
- FR-02: 파서 실패 시 프레임 드롭, 오류 카운트 증가, 이전 정상 상태 유지.
- FR-03: 변환 단계에서 SDK 정수/실수 변환 유틸을 사용한다.
- FR-04: Modbus 서버는 TCP `5002` 포트에서 listen.
- FR-05: 최신 관절 상태는 메모리에 thread-safe하게 저장.
- FR-06: Edge 클라이언트가 Holding/Input registers를 읽을 수 있어야 한다.
- FR-07: 자연어 명령은 구조화 명령으로 강제 변환 후에만 실행.
- FR-08: 안전 범위를 벗어나는 명령은 거부하고 로그를 남긴다.
- FR-09: 명령 실행 결과(성공/실패/사유)를 상태 레지스터에 반영.

## 8. 비기능 요구사항 (NFR)
- NFR-01: 데이터 지연 목표 < 200ms (수신->Modbus 반영)
- NFR-02: 24시간 연속 동작 시 비정상 종료 0회 목표
- NFR-03: 명령 추론 실패 시 Fail-safe (로봇 정지/무동작)
- NFR-04: 포트 5002는 방화벽에서 Edge 서버 IP만 허용 권장

## 9. 데이터 모델
### 9.1 내부 표준 스키마 (`JointState`)
```json
{
  "timestamp_ms": 0,
  "joint_deg": {"j1": 0.0, "j2": 0.0, "j3": 0.0, "j4": 0.0, "j5": 0.0, "j6": 0.0},
  "pose": {"x": 0.0, "y": 0.0, "z": 0.0, "rx": 0.0, "ry": 0.0, "rz": 0.0},
  "robot_state": 0,
  "error_code": 0,
  "quality": 1
}
```

### 9.2 ASCII 파싱 예시
입력(예시):
```text
J1:10.5,J2:-20.0,J3:30.2,J4:0.0,J5:45.0,J6:-10.0
```
파싱 결과:
- 키-값 추출
- SDK 변환 유틸로 float/int 캐스팅
- 범위 검증 후 `JointState` 반영

## 10. Modbus 포맷 및 Register Map (초안)
원칙:
- Modbus는 16-bit register 기반
- float32는 register 2개 사용
- 엔디안 규약 고정: Big-endian byte order, Big-endian word order

| 주소(0-based) | 타입 | 필드 | 설명 |
|---|---|---|---|
| 0-1 | float32 | j1_deg | 관절1 각도 |
| 2-3 | float32 | j2_deg | 관절2 각도 |
| 4-5 | float32 | j3_deg | 관절3 각도 |
| 6-7 | float32 | j4_deg | 관절4 각도 |
| 8-9 | float32 | j5_deg | 관절5 각도 |
| 10-11 | float32 | j6_deg | 관절6 각도 |
| 12-13 | uint32 | timestamp_ms_low32 | 갱신 시각 |
| 14 | uint16 | robot_state | Idle/Run/Error |
| 15 | uint16 | error_code | 최근 오류 코드 |
| 16 | uint16 | quality | 1=valid, 0=invalid |
| 20-21 | int32 | cmd_id | 마지막 명령 ID |
| 22 | uint16 | cmd_status | 0=idle,1=running,2=ok,3=fail |

참고:
- Edge 측과 주소 기준(0-based/40001-based) 문서화 필수
- 레지스터 확장 시 하위호환 유지

## 11. LLM 명령 추론 설계
### 11.1 입력/출력
- 입력: 자연어 텍스트 (예: "수평으로 오른쪽 90도로 움직여")
- 출력: 스키마 강제된 JSON 명령

예시 출력:
```json
{
  "intent": "move_joint",
  "joint": "j1",
  "mode": "relative",
  "delta_deg": 90,
  "speed_pct": 20,
  "reason": "right horizontal rotation maps to base joint"
}
```

### 11.2 실행 파이프라인
1. LLM Function Calling / JSON Schema 강제
2. Command Validator
- joint whitelist(`j1`~`j6`)
- angle limit check
- speed/accel limit check
- 위험 키워드(급가속, 반복) 방지
3. Robot Executor
- 현재 각도 + delta 계산
- SDK API 호출 (`move_joint` 계열)
4. Result Handler
- 성공/실패를 Modbus 상태 레지스터에 반영

### 11.3 안전 정책
- 범위 초과 시 실행 거부
- 애매한 명령(예: "조금만")은 기본값 정책 또는 재해석 템플릿 적용
- LLM raw 텍스트 결과를 직접 실행 금지 (반드시 구조화 JSON + validator)

## 12. 실패 시나리오 및 대응
- ASCII 깨짐/누락: 해당 프레임 폐기 + quality=0
- Modbus 클라이언트 과다접속: 연결 제한/큐잉
- LLM 오해석: validator에서 차단 후 fail code 기록
- 로봇 응답 timeout: 명령 중단, error_code 갱신

## 13. 에이전트 3인 검토 결과
### Agent A (낙관자)
- 단일 Python 프로세스로도 MVP 가능
- `pymodbus` + Mirobot SDK + 간단한 in-memory dict로 1차 구현 가능
- LLM도 초기에는 명령 5~10개 intent만 지원해 빠르게 검증 가능

### Agent B (비관자)
- 엔디안/레지스터 주소 해석 불일치로 Edge 연동 실패 위험 큼
- LLM 오추론이 직접 동작으로 이어지면 안전사고 위험
- Windows 장시간 운영 시 프로세스 중단/재시작 복구전략 필요

### Agent C (결론자)
채택안:
- 1단계는 단일 프로세스 MVP로 진행하되, 안전장치 우선 적용
- Modbus 레지스터 규약 문서를 Edge와 먼저 동결
- LLM 출력은 JSON Schema + Rule Validator 이중 게이트 적용
- 서비스 재기동 대비 watchdog/자동시작(작업 스케줄러 or NSSM) 적용

## 14. 구현 계획 (Sprint 제안)
### Sprint 1 (Gateway Core)
- ASCII Adapter + Parser + Converter
- In-memory Store
- Modbus TCP Server(5002) + Register Map 고정
- 단위 테스트(파서, 인코더)

### Sprint 2 (LLM Command)
- Intent 스키마 정의
- LLM 추론 -> Validator -> Executor
- 명령 상태를 Modbus에 반영
- 통합 테스트(텍스트 명령 -> 실제 관절 반영)

### Sprint 3 (Hardening)
- 장애 복구, 로그 회전, watchdog
- 보안 정책(방화벽/IP 허용)
- Edge 부하 테스트/장시간 soak test

## 15. 수용 기준 (Acceptance Criteria)
- AC-01: Edge에서 `ip_gateway:5002`로 j1~j6 값을 정상 읽음
- AC-02: ASCII 입력 1,000회 중 파싱 성공률 99% 이상
- AC-03: 텍스트 명령 "수평으로 오른쪽 90도로 움직여" 실행 시 j1이 +90도(허용오차 ±1도)
- AC-04: 범위 초과 명령은 로봇 미동작 + 실패 코드 기록
- AC-05: 게이트웨이 재시작 후 30초 내 서비스 복구

## 16. 권장 기술 스택
- Python 3.11+
- `pymodbus` (Modbus TCP Server)
- Mirobot Python SDK (ASCII 파싱/타입 변환 유틸 포함)
- `pydantic` (명령 스키마 검증)
- OpenAI API (function calling / structured output)
- `pytest` (단위/통합 테스트)

## 17. 실행 예시(개념)
```text
[Text Command]
"수평으로 오른쪽 90도로 움직여"
  -> [LLM]
{"intent":"move_joint","joint":"j1","mode":"relative","delta_deg":90}
  -> [Validator PASS]
  -> [Mirobot SDK Execute]
  -> [JointState Update]
  -> [Modbus Registers Updated @5002]
```

## 18. 초기 구현 체크리스트
- [ ] 포트 5002 방화벽 오픈 및 Edge IP 허용
- [ ] Mirobot SDK에서 실제 변환 함수명 확인
- [ ] Register map을 Edge 팀과 동결
- [ ] JSON Schema 기반 명령 실행 파이프 구성
- [ ] 파서/엔디안/명령 안전 테스트 작성
