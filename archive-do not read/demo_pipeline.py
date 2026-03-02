"""
demo_pipeline.py
----------------
Mirobot 새 ASCII 포맷 전체 파이프라인 데모.

[지원 포맷]
  <Idle,
   Angle(ABCDXYZ):10,-20,30,0,40,50,60,
   Cartesian coordinate(XYZ RxRyRz):150,-30,80,0,45,90,
   Pump PWM:128,
   Valve PWM:255>

[매핑]
  Angle  A→J1, B→J2, C→J3, D→J4, X→J5, Y→J6, Z→Gripper
  Cartesian X,Y,Z,Rx,Ry,Rz → 엔드이펙터 좌표 (포워드 키네마틱스 대체)
  Pump/Valve PWM → Modbus addr 17, 18 (확장 레지스터)

[시나리오]
  1차: 랜덤 샘플 데이터 자동 생성 → 전체 파이프라인 출력
  2차: 값 직접 입력 → 전체 파이프라인 출력

[실행]
  python demo_pipeline.py
"""

import sys
import re
import time
import random
from dataclasses import dataclass
from typing import Optional

# Windows cp949 인코딩 오류 방지
if hasattr(sys.stdout, "reconfigure"):
    sys.stdout.reconfigure(encoding="utf-8")
if hasattr(sys.stderr, "reconfigure"):
    sys.stderr.reconfigure(encoding="utf-8")

# 내부 모듈
from mirobot_gateway.mirobot_interface import MirobotJointData
from mirobot_gateway.data_converter import (
    DataConverter, ModbusRegisterBlock, StatusBit,
    EndEffectorPose, TOTAL_REGISTERS,
)


# ─────────────────────────────────────────────────────────────────────────────
# 새 ASCII 포맷 데이터 컨테이너
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class MirobotFullData:
    """
    새 포맷에서 파싱된 전체 Mirobot 데이터.

    Angle(ABCDXYZ) 7개 값:
      A,B,C,D → J1~J4 (rotation)
      X,Y     → J5,J6 (wrist/hand)
      Z       → Gripper (mm)
    """
    # 상태
    status: str           # "Idle", "Moving", "Homed" 등

    # Angle 필드 (ABCDXYZ)
    a: float              # J1 (deg), ±160°
    b: float              # J2 (deg), -30~+90°
    c: float              # J3 (deg), ±80°
    d: float              # J4 (deg), ±160°
    x_ang: float          # J5 (deg), -80~+90°
    y_ang: float          # J6 (deg), ±160°
    z_ang: float          # Gripper (mm), 0~35

    # Cartesian coordinate (XYZ RxRyRz)
    cart_x:  float        # X (mm)
    cart_y:  float        # Y (mm)
    cart_z:  float        # Z (mm)
    cart_rx: float        # Rx/Roll (deg)
    cart_ry: float        # Ry/Pitch (deg)
    cart_rz: float        # Rz/Yaw (deg)

    # PWM
    pump_pwm:  int        # 0~255
    valve_pwm: int        # 0~255


# ─────────────────────────────────────────────────────────────────────────────
# 새 포맷 파서
# ─────────────────────────────────────────────────────────────────────────────

# 앵글 패턴: Angle(ABCDXYZ):v1,v2,v3,v4,v5,v6,v7
_ANGLE_RE = re.compile(
    r'Angle\(ABCDXYZ\)\s*:\s*'
    r'([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)',
    re.IGNORECASE,
)
# 카르테시안 패턴
_CART_RE = re.compile(
    r'Cartesian coordinate\(XYZ RxRyRz\)\s*:\s*'
    r'([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+),([-\d.]+)',
    re.IGNORECASE,
)
_PUMP_RE  = re.compile(r'Pump PWM\s*:\s*(\d+)',  re.IGNORECASE)
_VALVE_RE = re.compile(r'Valve PWM\s*:\s*(\d+)', re.IGNORECASE)
_STATUS_RE = re.compile(r'<\s*(\w+)\s*,', re.IGNORECASE)


def parse_new_format(text: str) -> Optional[MirobotFullData]:
    """
    새 ASCII 포맷 문자열 → MirobotFullData.
    파싱 실패 시 None 반환.
    """
    # 각도
    m_angle = _ANGLE_RE.search(text)
    if not m_angle:
        return None
    a, b, c, d, x, y, z = (float(v) for v in m_angle.groups())

    # 카르테시안
    m_cart = _CART_RE.search(text)
    if not m_cart:
        return None
    cx, cy, cz, crx, cry, crz = (float(v) for v in m_cart.groups())

    # PWM
    pump  = int(_PUMP_RE.search(text).group(1))  if _PUMP_RE.search(text)  else 0
    valve = int(_VALVE_RE.search(text).group(1)) if _VALVE_RE.search(text) else 0

    # 상태
    m_st  = _STATUS_RE.search(text)
    status = m_st.group(1) if m_st else "Unknown"

    return MirobotFullData(
        status=status,
        a=a, b=b, c=c, d=d, x_ang=x, y_ang=y, z_ang=z,
        cart_x=cx, cart_y=cy, cart_z=cz,
        cart_rx=crx, cart_ry=cry, cart_rz=crz,
        pump_pwm=pump, valve_pwm=valve,
    )


# ─────────────────────────────────────────────────────────────────────────────
# 변환 헬퍼
# ─────────────────────────────────────────────────────────────────────────────

def to_joint_data(d: MirobotFullData) -> MirobotJointData:
    """MirobotFullData → MirobotJointData (DataConverter 호환)."""
    return MirobotJointData(
        j1=d.a, j2=d.b, j3=d.c, j4=d.d,
        j5=d.x_ang, j6=d.y_ang,
        gripper=d.z_ang,
        timestamp=time.time(),
        is_valid=True,
    )


def to_ee_pose(d: MirobotFullData) -> EndEffectorPose:
    """Cartesian 좌표를 EndEffectorPose로 변환 (포워드 키네마틱스 대체)."""
    return EndEffectorPose(
        x=d.cart_x,  y=d.cart_y,  z=d.cart_z,
        roll=d.cart_rx, pitch=d.cart_ry, yaw=d.cart_rz,
    )


def _f2u(value: float, scale: int) -> int:
    """float → uint16 (스케일링 + 2의 보수)."""
    s = max(-32768, min(32767, round(value * scale)))
    return s + 65536 if s < 0 else s


def _u2s(uint16: int) -> int:
    """uint16 → int16."""
    return uint16 - 65536 if uint16 > 32767 else uint16


# ─────────────────────────────────────────────────────────────────────────────
# 파이프라인 출력
# ─────────────────────────────────────────────────────────────────────────────

_REG_NAMES = {
    0:'J1(A)', 1:'J2(B)', 2:'J3(C)', 3:'J4(D)', 4:'J5(X)', 5:'J6(Y)',
    6:'EE_X',  7:'EE_Y',  8:'EE_Z',
    9:'EE_Rx', 10:'EE_Ry', 11:'EE_Rz',
    12:'Gripper', 13:'STATUS',
    14:'TS_LOW', 15:'TS_HIGH', 16:'LLM_ST',
    17:'PumpPWM', 18:'ValvePWM',
}


def show_pipeline(raw_text: str):
    """ASCII 입력을 받아 전체 파이프라인을 단계별로 출력."""

    W = 70
    print()
    print('═' * W)
    print('  [입력] Mirobot ASCII 데이터')
    print('═' * W)
    for line in raw_text.strip().split('\n'):
        print(f'    {line}')

    # ── STEP 1: 파싱 ──────────────────────────────────────────────────────────
    data = parse_new_format(raw_text)
    if data is None:
        print('\n  ❌ 파싱 실패: 포맷을 확인하세요.')
        return

    print()
    print('─' * W)
    print('  [STEP 1] ASCII 파싱 → Python 객체 (MirobotFullData)')
    print('─' * W)
    print(f'    Status    : {data.status}')
    print(f'    Angle     : A={data.a:+.2f}°  B={data.b:+.2f}°  C={data.c:+.2f}°  D={data.d:+.2f}°')
    print(f'                X={data.x_ang:+.2f}°  Y={data.y_ang:+.2f}°  Z(Grip)={data.z_ang:.2f}mm')
    print(f'    Cartesian : X={data.cart_x:+.1f}  Y={data.cart_y:+.1f}  Z={data.cart_z:+.1f} mm')
    print(f'                Rx={data.cart_rx:+.1f}°  Ry={data.cart_ry:+.1f}°  Rz={data.cart_rz:+.1f}°')
    print(f'    Pump PWM  : {data.pump_pwm}')
    print(f'    Valve PWM : {data.valve_pwm}')

    # ── STEP 2: float → uint16 변환 ───────────────────────────────────────────
    print()
    print('─' * W)
    print('  [STEP 2] float → uint16 변환 (Modbus 16-bit Holding Register 인코딩)')
    print('           규칙: 각도×100, 거리×10 → int16 클램프 → 2의 보수 uint16')
    print('─' * W)
    print(f'    {"이름":<14}  {"원본":>10}  {"×scale":>8}  {"int16":>7}  {"uint16":>7}  {"hex":>7}  {"복원"}')
    print(f'    {"─"*65}')

    rows = [
        # (이름, 값, scale, 단위, 복원 scale)
        ('J1 (A)',      data.a,        100, 'deg',  100),
        ('J2 (B)',      data.b,        100, 'deg',  100),
        ('J3 (C)',      data.c,        100, 'deg',  100),
        ('J4 (D)',      data.d,        100, 'deg',  100),
        ('J5 (X)',      data.x_ang,    100, 'deg',  100),
        ('J6 (Y)',      data.y_ang,    100, 'deg',  100),
        ('EE_X',        data.cart_x,    10, 'mm',    10),
        ('EE_Y',        data.cart_y,    10, 'mm',    10),
        ('EE_Z',        data.cart_z,    10, 'mm',    10),
        ('EE_Rx',       data.cart_rx,  100, 'deg',  100),
        ('EE_Ry',       data.cart_ry,  100, 'deg',  100),
        ('EE_Rz',       data.cart_rz,  100, 'deg',  100),
        ('Gripper(Z)',  data.z_ang,     10, 'mm',    10),
    ]
    for name, val, scale, unit, rscale in rows:
        i16  = max(-32768, min(32767, round(val * scale)))
        u16  = i16 + 65536 if i16 < 0 else i16
        back = _u2s(u16) / rscale
        print(
            f'    {name:<14}  {val:>+10.2f}'
            f'  ×{scale:<6}  {i16:>7}  {u16:>7}  {u16:>5X}h  '
            f'{back:+.2f} {unit}'
        )

    # Pump / Valve: 직접 저장 (스케일 없음)
    for name, val in [('PumpPWM', data.pump_pwm), ('ValvePWM', data.valve_pwm)]:
        u16 = max(0, min(255, val))
        print(
            f'    {name:<14}  {val:>10}  (직접)    {val:>7}  {u16:>7}  {u16:>5X}h  '
            f'{u16} (0-255 PWM)'
        )

    # ── STEP 3: 레지스터 블록 생성 ─────────────────────────────────────────────
    joint   = to_joint_data(data)
    ee_pose = to_ee_pose(data)
    status_flags = StatusBit.CONNECTED | (StatusBit.MOVING if data.status != 'Idle' else 0)

    block = DataConverter.joint_data_to_registers(
        joint_data=joint,
        status_flags=status_flags,
        ee_pose=ee_pose,
    )

    # 확장 레지스터: Pump(17), Valve(18)
    regs = block.to_list()
    regs[17] = max(0, min(255, data.pump_pwm))
    regs[18] = max(0, min(255, data.valve_pwm))

    print()
    print('─' * W)
    print('  [STEP 3] Modbus Holding Register 블록')
    print('           → DataBlock(RAM)에 저장 / Edge 서버 FC03 폴링 응답')
    print('─' * W)
    print(f'    {"addr":>5}  {"이름":<12}  {"uint16":>7}  {"hex":>7}  {"Edge가 읽는 값"}')
    print(f'    {"─"*55}')

    for addr in range(19):
        val  = regs[addr]
        name = _REG_NAMES.get(addr, f'[{addr}]')

        if 0 <= addr <= 5:
            restore = f'{_u2s(val)/100:+.2f} deg'
        elif 6 <= addr <= 8:
            restore = f'{_u2s(val)/10:+.1f} mm'
        elif 9 <= addr <= 11:
            restore = f'{_u2s(val)/100:+.2f} deg'
        elif addr == 12:
            restore = f'{_u2s(val)/10:.1f} mm'
        elif addr == 13:
            parts = []
            if val & 0x01: parts.append('CONNECTED')
            if val & 0x02: parts.append('MOVING')
            restore = '|'.join(parts) if parts else 'IDLE'
        elif addr == 17:
            restore = f'Pump PWM = {val}'
        elif addr == 18:
            restore = f'Valve PWM = {val}'
        else:
            restore = f'(raw={val})'

        print(f'    {addr:>5}  {name:<12}  {val:>7}  {val:>5X}h  {restore}')

    # ── STEP 4: 바이트 스트림 (TCP 레벨) ──────────────────────────────────────
    print()
    print('─' * W)
    print('  [STEP 4] TCP 전송 바이트 스트림 (Modbus FC03 응답)')
    print('           big-endian uint16 → 2바이트씩 전송')
    print('─' * W)
    print(f'    {"addr":<6} {"이름":<12} {"byte[HI]":>9} {"byte[LO]":>9}  {"raw":<5}  {"복원값"}')
    print(f'    {"─"*60}')
    for addr in range(13):  # J1~J6 + EE + Gripper
        val  = regs[addr]
        hi   = (val >> 8) & 0xFF
        lo   = val & 0xFF
        name = _REG_NAMES.get(addr, '?')

        if addr <= 5:
            restore = f'{_u2s(val)/100:+.2f} deg'
        elif addr <= 8:
            restore = f'{_u2s(val)/10:+.1f} mm'
        elif addr <= 11:
            restore = f'{_u2s(val)/100:+.2f} deg'
        else:
            restore = f'{_u2s(val)/10:.1f} mm'

        print(f'    {addr:<6} {name:<12}  0x{hi:02X}         0x{lo:02X}  {val:<5}  {restore}')

    # 최종 배열 요약
    print()
    used = regs[:19]
    hex_str = ' '.join(f'{v:04X}' for v in used)
    print(f'    전체 uint16 배열 [addr 0~18]:')
    print(f'    {hex_str}')
    print()
    print('    ✅ ASCII → 파싱 → float → uint16 레지스터 → RAM 저장 완료')
    print()


# ─────────────────────────────────────────────────────────────────────────────
# 1차 시나리오: 랜덤 데이터 생성
# ─────────────────────────────────────────────────────────────────────────────

def make_random_ascii() -> str:
    """Mirobot 물리 한계 내 랜덤 샘플 데이터 생성."""
    a  = round(random.uniform(-160,  160), 2)
    b  = round(random.uniform( -30,   90), 2)
    c  = round(random.uniform( -80,   80), 2)
    d  = round(random.uniform(-160,  160), 2)
    x  = round(random.uniform( -80,   90), 2)
    y  = round(random.uniform(-160,  160), 2)
    z  = round(random.uniform(   0,   35), 2)

    cx  = round(random.uniform(-300,  300), 1)
    cy  = round(random.uniform(-300,  300), 1)
    cz  = round(random.uniform(  50,  450), 1)
    crx = round(random.uniform(-180,  180), 1)
    cry = round(random.uniform(-180,  180), 1)
    crz = round(random.uniform(-180,  180), 1)

    pump  = random.randint(0, 255)
    valve = random.randint(0, 255)

    return (
        f'<Idle,\n'
        f' Angle(ABCDXYZ):{a},{b},{c},{d},{x},{y},{z},\n'
        f' Cartesian coordinate(XYZ RxRyRz):{cx},{cy},{cz},{crx},{cry},{crz},\n'
        f' Pump PWM:{pump},\n'
        f' Valve PWM:{valve}>'
    )


# ─────────────────────────────────────────────────────────────────────────────
# 2차 시나리오: 사용자 직접 입력
# ─────────────────────────────────────────────────────────────────────────────

def get_user_input() -> str:
    """
    사용자가 ASCII 포맷 전체를 직접 붙여넣거나 입력.
    '>' 문자가 포함된 줄이 오거나 빈 줄을 두 번 입력하면 종료.
    """
    print()
    print('  아래 포맷으로 입력 후 마지막 줄 끝에 > 를 입력하세요.')
    print('  (한 줄 또는 여러 줄, > 로 끝나면 자동 완료)')
    print()
    print('  예시:')
    print('    <Idle,')
    print('     Angle(ABCDXYZ):10,-20,30,0,40,50,60,')
    print('     Cartesian coordinate(XYZ RxRyRz):150,-30,80,0,45,90,')
    print('     Pump PWM:128,')
    print('     Valve PWM:255>')
    print()

    lines = []
    while True:
        try:
            line = input('  > ' if not lines else '    ')
        except EOFError:
            break
        lines.append(line)
        # '>' 문자가 포함된 줄이 오면 종료
        if '>' in line:
            break
        # 빈 줄 두 번 연속이면 종료
        if len(lines) >= 2 and lines[-1].strip() == '' and lines[-2].strip() == '':
            break

    return '\n'.join(lines)


# ─────────────────────────────────────────────────────────────────────────────
# 진입점
# ─────────────────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    W = 70
    print()
    print('╔' + '═' * (W - 2) + '╗')
    print('║  Mirobot 데이터 파이프라인 데모' + ' ' * (W - 35) + '║')
    print('║  ASCII → 파싱 → float → uint16 레지스터 → Modbus DataBlock' + ' ' * (W - 62) + '║')
    print('╚' + '═' * (W - 2) + '╝')
    print()
    print('  레지스터 맵:')
    print('    addr 0~5  : J1~J6 각도 (×100 int16)')
    print('    addr 6~11 : 엔드이펙터 XYZ(×10) + RxRyRz(×100)')
    print('    addr 12   : Gripper (×10)')
    print('    addr 13   : STATUS 비트플래그')
    print('    addr 14~15: 타임스탬프 (32bit → HI/LO)')
    print('    addr 17   : Pump PWM (직접 저장)')
    print('    addr 18   : Valve PWM (직접 저장)')

    while True:
        print()
        print('  ┌────────────────────────────────┐')
        print('  │  [1] 1차 시나리오: 랜덤 샘플   │')
        print('  │  [2] 2차 시나리오: 직접 입력   │')
        print('  │  [q] 종료                      │')
        print('  └────────────────────────────────┘')
        choice = input('  선택: ').strip().lower()

        if choice == '1':
            ascii_str = make_random_ascii()
            show_pipeline(ascii_str)

        elif choice == '2':
            ascii_str = get_user_input()
            show_pipeline(ascii_str)

        elif choice in ('q', 'quit', 'exit'):
            print()
            print('  데모 종료.')
            break
        else:
            print('  ⚠  1, 2, q 중에서 선택하세요.')
