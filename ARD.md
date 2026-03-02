# ARD: Mirobot Edge Gateway - 구현 추적 문서
## Architecture Requirements Document

> **목적**: 구현 요구사항 추적 (완료 / 미완료 / 부분)
> **업데이트**: 작업 진행에 따라 실시간 갱신

---

## 범례
- ✅ 완료 (테스트 통과)
- 🔄 진행 중
- ❌ 미완료
- ⚠️ 부분 완료 (이슈 있음)

---

## 핵심 요구사항 (Core Requirements)

### R-01: Mirobot ASCII 데이터 수신
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| Serial(USB) 연결 수신 | ❌ | `mirobot_gateway/mirobot_interface.py:121` | 실제 로봇 연결 시 테스트 필요 |
| WiFi(TCP) 연결 수신 | ❌ | `mirobot_gateway/mirobot_interface.py:243` | 실제 로봇 연결 시 테스트 필요 |
| 시뮬레이션 데이터 생성 | ✅ | `demo_simulate.py:36` | 사인파 가상 데이터, 동작 확인 완료 |

### R-02: ASCII 문자열 파싱
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| 정규식 파싱 구현 | ✅ | `mirobot_gateway/mirobot_interface.py:74` | `A1:xx.xx A2:xx.xx ...` 포맷 |
| float 변환 | ✅ | `mirobot_gateway/mirobot_interface.py:100` | `MirobotParser.parse()` |
| 파싱 실패 시 None 반환 | ✅ | `mirobot_gateway/mirobot_interface.py:92` | 예외 대신 None |
| 비정상 입력 방어 | ⚠️ | `mirobot_gateway/mirobot_interface.py:87` | 비ASCII 바이트 방어 부분 구현 |

### R-03: Modbus 권장 포맷 변환
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| float → int16 (x100 스케일링) | ✅ | `mirobot_gateway/data_converter.py:141` | `DataConverter.float_to_int16_scaled()` |
| int16 → uint16 (2의 보수) | ✅ | `mirobot_gateway/data_converter.py:150` | 음수 처리 완료 |
| 관절 6개 → 레지스터 6개 (J1~J6) | ✅ | `mirobot_gateway/data_converter.py:196` | addr 0~5 |
| 타임스탬프 32bit → 2×16bit | ✅ | `mirobot_gateway/data_converter.py:163` | low/high 분리 |
| 상태 비트플래그 | ✅ | `mirobot_gateway/data_converter.py:77` | CONNECTED/MOVING/ERROR/LLM_ACTIVE |

### R-04: Windows RAM 메모리 저장
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| Modbus DataBlock (RAM) | ✅ | `mirobot_gateway/modbus_server.py:63` | `ModbusSequentialDataBlock` |
| 레지스터 업데이트 (`setValues`) | ✅ | `mirobot_gateway/modbus_server.py:110` | `update_registers()` |
| 레지스터 읽기 (`getValues`) | ✅ | `mirobot_gateway/modbus_server.py:142` | `read_registers()` |

### R-05: Modbus TCP Listen (port 5002)
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| 포트 5002 바인딩 | ✅ | `mirobot_gateway/modbus_server.py:167` | `StartAsyncTcpServer` |
| 외부 클라이언트 연결 수락 | ✅ | 테스트 완료 | `demo_modbus_client.py` 연결 확인 |
| FC03 Read Holding Registers | ✅ | 테스트 완료 | 64회 폴링 0~3ms 지연 |

### R-06: Listen 지속 시간 제어
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| `--duration true` → 무한 실행 | ✅ | `gateway.py:duration_watchdog()` | `await stop_ev.wait()` |
| `--duration 10` → 10초 후 종료 | ✅ | `gateway.py:duration_watchdog()` | 카운트다운 로그 포함 |
| 종료 시 정상 cleanup | ✅ | `gateway.py:run_gateway()` finally | 모든 태스크 cancel |

### R-07: 1초마다 메모리 로그 출력
| 항목 | 상태 | 파일 | 비고 |
|------|------|------|------|
| 1초 주기 메모리 스냅샷 로그 | ✅ | `gateway.py:memory_log_loop()` | `asyncio.sleep(1.0)` |
| 관절 각도 J1~J6 (float, 역변환) | ✅ | `gateway.py:memory_log_loop()` | `+12.00°` 형식 |
| 레지스터 원본값 (uint16 hex) | ✅ | `gateway.py:memory_log_loop()` | `0x04B0` 형식 |
| 상태 비트 (CONNECTED/MOVING) | ✅ | `gateway.py:memory_log_loop()` | `status=CONNECTED\|MOVING` |
| 데이터 레이트 / 업데이트 횟수 / 오류 수 | ✅ | `gateway.py:memory_log_loop()` | `rate=9.2Hz` |

---

## E2E 테스트 결과

### 테스트 1: 시뮬레이션 파이프라인 (2026-02-27)
| 항목 | 결과 |
|------|------|
| 서버 기동 | ✅ pass |
| 시뮬 데이터 생성 (9.2Hz) | ✅ pass |
| 파싱 → 변환 → 레지스터 저장 | ✅ pass |
| 클라이언트 연결 (`demo_modbus_client.py`) | ✅ pass |
| 64회 폴링, 0~3ms 지연 | ✅ pass |
| 관절값 연속성 (사인파) | ✅ pass |

### 테스트 2: gateway.py E2E (2026-02-27)
| 항목 | 결과 |
|------|------|
| `--duration 30` 30초 자동 종료 | ✅ pass |
| 카운트다운 로그 (30→1초) | ✅ pass |
| 1초 메모리 로그 (J1~J6 float + hex + 상태) | ✅ pass |
| 시뮬레이션 9.4Hz, 287 업데이트, 파싱 오류 0회 | ✅ pass |
| `demo_modbus_client.py` E2E 동시 연결 | ✅ pass |
| 130회+ 폴링, 지연 0~3ms | ✅ pass |
| 관절값 연속성 (사인파 변화 확인) | ✅ pass |
| 종료 시 cleanup + 최종 요약 출력 | ✅ pass |

---

## 미결 이슈 (Open Issues)

| ID | 이슈 | 심각도 | 상태 |
|----|------|--------|------|
| I-01 | 실제 Mirobot Serial 연결 테스트 미실시 | High | Open |
| I-02 | `demo_modbus_client.py` `°` 문자 터미널 인코딩 깨짐 | Low | Open |
| I-03 | `asyncio.WindowsSelectorEventLoopPolicy` Python 3.16 deprecated 경고 | Low | Open |
| I-04 | `gateway.py` 미생성 (R-06, R-07 미구현) | High | ✅ 완료 |

---

## 파일 목록

```
mirobot-edge/
├── gateway.py                  ← ✅ 완료 (R-06, R-07, E2E 테스트 통과)
├── ARD.md                      ← 이 파일
├── PRD.md                      ← 설계 문서
├── mirobot_gateway/
│   ├── mirobot_interface.py    ← ✅ ASCII 파싱
│   ├── data_converter.py       ← ✅ 포맷 변환
│   ├── modbus_server.py        ← ✅ Modbus TCP 서버
│   └── state_manager.py        ← ✅ 공유 상태 관리
├── demo_simulate.py            ← ✅ 시뮬레이션 테스트
└── demo_modbus_client.py       ← ✅ Edge 클라이언트 테스트
```
