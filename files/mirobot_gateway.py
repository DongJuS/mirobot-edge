"""
Mirobot Serial Gateway + Modbus TCP Server
- 시리얼로 로봇 직접 제어
- Modbus TCP로 외부 시스템에 데이터 제공
- Studio 없이 독립 실행

사용법:
1. Studio 완전 종료
2. python mirobot_gateway.py 실행
"""

import serial
import serial.tools.list_ports
import threading
import time
import re
from datetime import datetime
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext, ModbusSequentialDataBlock
from pymodbus.server import StartTcpServer


# ============ 설정 ============
SERIAL_PORT = "COM6"  # 로봇 COM 포트
SERIAL_BAUD = 115200

MODBUS_IP = "0.0.0.0"
MODBUS_PORT = 5002

UPDATE_INTERVAL = 0.3  # 데이터 업데이트 주기 (초)
# ==============================


class MirobotSerial:
    """Mirobot 시리얼 직접 통신 클래스"""
    
    def __init__(self, port=SERIAL_PORT, baud=SERIAL_BAUD):
        self.port = port
        self.baud = baud
        self.ser = None
        self.connected = False
        self.lock = threading.Lock()
        
        # 현재 상태
        self.state = "Unknown"
        self.angles = [0.0] * 7  # A, B, C, D, X, Y, Z
        self.coordinates = [0.0] * 6  # X, Y, Z, RX, RY, RZ
        self.pump_pwm = 0
        self.valve_pwm = 0
        self.motion_mode = 0
    
    def find_port(self):
        """COM 포트 자동 감지"""
        for p in serial.tools.list_ports.comports():
            if 'USB' in p.description or 'CH340' in p.description:
                print(f"[i] 로봇 포트 감지: {p.device} ({p.description})")
                return p.device
        return None
    
    def connect(self):
        """시리얼 연결"""
        try:
            # 포트 자동 감지 시도
            port = self.find_port() or self.port
            
            self.ser = serial.Serial(port, self.baud, timeout=2)
            time.sleep(2)  # 연결 안정화
            self.ser.reset_input_buffer()
            self.connected = True
            print(f"[✓] 시리얼 연결 성공: {port}")
            return True
        except Exception as e:
            print(f"[✗] 시리얼 연결 실패: {e}")
            return False
    
    def disconnect(self):
        """연결 해제"""
        if self.ser:
            self.ser.close()
            self.connected = False
            print("[✓] 시리얼 연결 해제")
    
    def send_command(self, cmd):
        """명령 전송 및 응답 대기"""
        if not self.connected:
            return None
        
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write(f"{cmd}\r\n".encode())
                time.sleep(0.1)
                response = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                return response
            except Exception as e:
                print(f"[!] 명령 전송 실패: {e}")
                return None
    
    def parse_status(self, response):
        """상태 응답 파싱"""
        if not response:
            return False
        
        # 상태 파싱: <State,Angle(ABCDXYZ):...,Cartesian coordinate(XYZ RxRyRz):...>
        try:
            # 상태 추출 (Idle, Alarm, Run 등)
            state_match = re.search(r'<(\w+),', response)
            if state_match:
                self.state = state_match.group(1)
            
            # 각도 추출
            angle_match = re.search(r'Angle\(ABCDXYZ\):([\d\.\-,]+)', response)
            if angle_match:
                angles_str = angle_match.group(1)
                self.angles = [float(a) for a in angles_str.split(',')]
            
            # 좌표 추출
            coord_match = re.search(r'Cartesian coordinate\(XYZ RxRyRz\):([\d\.\-,]+)', response)
            if coord_match:
                coords_str = coord_match.group(1)
                self.coordinates = [float(c) for c in coords_str.split(',')]
            
            # PWM 추출
            pump_match = re.search(r'Pump PWM:(\d+)', response)
            if pump_match:
                self.pump_pwm = int(pump_match.group(1))
            
            valve_match = re.search(r'Valve PWM:(\d+)', response)
            if valve_match:
                self.valve_pwm = int(valve_match.group(1))
            
            # 모션 모드 추출
            mode_match = re.search(r'Motion_MODE:(\d+)', response)
            if mode_match:
                self.motion_mode = int(mode_match.group(1))
            
            return True
        except Exception as e:
            print(f"[!] 파싱 에러: {e}")
            return False
    
    def update_status(self):
        """상태 업데이트"""
        response = self.send_command("?")
        return self.parse_status(response)
    
    def home(self):
        """홈 명령 (모든 축 동시)"""
        print("[i] 홈 명령 실행 중...")
        response = self.send_command("$H")
        return response
    
    def home_individual(self):
        """홈 명령 (축별 순차)"""
        print("[i] 개별 홈 명령 실행 중...")
        response = self.send_command("$HH")
        return response
    
    def go_to_zero(self):
        """원점 이동"""
        return self.send_command("M21 G90 G01 X0 Y0 Z0 A0 B0 C0 F2000")
    
    def go_to_axis(self, a1, a2, a3, a4, a5, a6, speed=2000):
        """각도 모드로 이동"""
        cmd = f"M21 G90 G01 X{a1} Y{a2} Z{a3} A{a4} B{a5} C{a6} F{speed}"
        return self.send_command(cmd)
    
    def go_to_cartesian(self, x, y, z, rx, ry, rz, speed=2000):
        """직교 좌표 모드로 이동"""
        cmd = f"M20 G90 G01 X{x} Y{y} Z{z} A{rx} B{ry} C{rz} F{speed}"
        return self.send_command(cmd)
    
    def set_speed(self, speed):
        """속도 설정"""
        return self.send_command(f"F{speed}")
    
    def pump(self, mode):
        """펌프 제어 (0:끄기, 1:흡입, 2:불기)"""
        return self.send_command(f"M3S{mode}")
    
    def gripper(self, open_gripper):
        """그리퍼 제어 (True:열기, False:닫기)"""
        cmd = "M3S40" if open_gripper else "M3S65"
        return self.send_command(cmd)
    
    def unlock(self):
        """알람 해제"""
        return self.send_command("$X")
    
    def get_version(self):
        """버전 조회"""
        return self.send_command("$V")


class ModbusGateway:
    """Modbus TCP 서버"""
    
    def __init__(self, robot):
        self.robot = robot
        
        # Modbus 데이터 저장소 (50개 레지스터)
        self.store = ModbusSlaveContext(
            hr=ModbusSequentialDataBlock(0, [0] * 50)
        )
        self.context = ModbusServerContext(slaves=self.store, single=True)
        self.running = False
    
    def update_registers(self):
        """로봇 데이터를 Modbus 레지스터에 업데이트
        
        레지스터 맵:
        - 0~6: 각도 (A, B, C, D, X, Y, Z) × 100
        - 10~15: 좌표 (X, Y, Z, RX, RY, RZ) × 100
        - 20: 상태 코드 (0=Unknown, 1=Idle, 2=Run, 3=Alarm)
        - 21: Pump PWM
        - 22: Valve PWM
        - 23: Motion Mode
        """
        # 각도 (×100 스케일)
        scaled_angles = [int(a * 100) for a in self.robot.angles]
        self.context[0].setValues(3, 0, scaled_angles)
        
        # 좌표 (×100 스케일)
        scaled_coords = [int(c * 100) for c in self.robot.coordinates]
        self.context[0].setValues(3, 10, scaled_coords)
        
        # 상태 코드
        state_map = {"Unknown": 0, "Idle": 1, "Run": 2, "Alarm": 3}
        state_code = state_map.get(self.robot.state, 0)
        self.context[0].setValues(3, 20, [state_code])
        
        # PWM, 모드
        self.context[0].setValues(3, 21, [self.robot.pump_pwm])
        self.context[0].setValues(3, 22, [self.robot.valve_pwm])
        self.context[0].setValues(3, 23, [self.robot.motion_mode])
    
    def run_server(self):
        """Modbus 서버 실행"""
        print(f"[✓] Modbus 서버 시작: {MODBUS_IP}:{MODBUS_PORT}")
        StartTcpServer(context=self.context, address=(MODBUS_IP, MODBUS_PORT))
    
    def start(self):
        """게이트웨이 시작"""
        # 서버 스레드
        server_thread = threading.Thread(target=self.run_server, daemon=True)
        server_thread.start()
        
        self.running = True


def print_header():
    """헤더 출력"""
    print("\n" + "="*70)
    print(" Mirobot Serial Gateway + Modbus TCP Server")
    print("="*70)
    print(f" 시리얼 포트: {SERIAL_PORT}")
    print(f" Modbus 서버: {MODBUS_IP}:{MODBUS_PORT}")
    print("="*70)


def print_status(robot):
    """상태 출력"""
    now = datetime.now().strftime("%H:%M:%S")
    
    # 상태 색상 (콘솔에서는 텍스트로)
    state_indicator = {
        "Idle": "[대기]",
        "Run": "[동작]",
        "Alarm": "[알람]",
        "Unknown": "[???]"
    }.get(robot.state, "[???]")
    
    print(f"\r[{now}] {state_indicator} "
          f"A1={robot.angles[0]:>6.1f} A2={robot.angles[1]:>6.1f} A3={robot.angles[2]:>6.1f} "
          f"A4={robot.angles[3]:>6.1f} A5={robot.angles[4]:>6.1f} A6={robot.angles[5]:>6.1f}", 
          end="", flush=True)


def main():
    print_header()
    
    # 1. 로봇 연결
    robot = MirobotSerial()
    if not robot.connect():
        print("\n[!] 로봇 연결 실패")
        print("    - Studio가 종료되어 있는지 확인")
        print("    - COM 포트 번호 확인")
        return
    
    # 2. 초기 상태 확인
    robot.update_status()
    print(f"[i] 로봇 상태: {robot.state}")
    
    # 알람 상태면 홈 필요
    if robot.state == "Alarm":
        print("[i] 알람 상태 - 홈 명령이 필요합니다")
        user_input = input("    홈 명령 실행? (y/n): ")
        if user_input.lower() == 'y':
            robot.unlock()
            time.sleep(0.5)
            robot.home_individual()
            print("[i] 홈 명령 실행 중... 완료까지 대기")
            time.sleep(15)
    
    # 3. Modbus 게이트웨이 시작
    gateway = ModbusGateway(robot)
    gateway.start()
    time.sleep(1)
    
    # 4. 메인 루프
    print("\n[i] 실시간 모니터링 시작 (Ctrl+C로 종료)")
    print("[i] 외부 시스템은 포트 5002로 연결 가능\n")
    
    try:
        while True:
            # 상태 업데이트
            robot.update_status()
            gateway.update_registers()
            
            # 출력
            print_status(robot)
            
            time.sleep(UPDATE_INTERVAL)
            
    except KeyboardInterrupt:
        print("\n\n[i] 종료 중...")
    finally:
        robot.disconnect()
        print("[✓] 완료")


if __name__ == "__main__":
    main()
