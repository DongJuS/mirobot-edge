"""
Mirobot Gateway + 자동 동작
mirobot_gateway_with_motion.py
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
SERIAL_PORT = "COM6"
SERIAL_BAUD = 115200

MODBUS_IP = "0.0.0.0"
MODBUS_PORT = 5002

UPDATE_INTERVAL = 0.3
# ==============================


class MirobotSerial:
    def __init__(self, port=SERIAL_PORT, baud=SERIAL_BAUD):
        self.port = port
        self.baud = baud
        self.ser = None
        self.connected = False
        self.lock = threading.Lock()
        
        self.state = "Unknown"
        self.angles = [0.0] * 7
        self.coordinates = [0.0] * 6
        self.pump_pwm = 0
        self.valve_pwm = 0
        self.motion_mode = 0
    
    def find_port(self):
        for p in serial.tools.list_ports.comports():
            if 'USB' in p.description or 'CH340' in p.description:
                return p.device
        return None
    
    def connect(self):
        try:
            port = self.find_port() or self.port
            self.ser = serial.Serial(port, self.baud, timeout=2)
            time.sleep(2)
            self.ser.reset_input_buffer()
            self.connected = True
            print(f"[✓] 시리얼 연결 성공: {port}")
            return True
        except Exception as e:
            print(f"[✗] 시리얼 연결 실패: {e}")
            return False
    
    def disconnect(self):
        if self.ser:
            self.ser.close()
            self.connected = False
    
    def send_command(self, cmd):
        if not self.connected:
            return None
        with self.lock:
            try:
                self.ser.reset_input_buffer()
                self.ser.write(f"{cmd}\r\n".encode())
                time.sleep(0.1)
                response = self.ser.read(self.ser.in_waiting).decode('utf-8', errors='ignore')
                return response
            except:
                return None
    
    def parse_status(self, response):
        if not response:
            return False
        try:
            state_match = re.search(r'<(\w+),', response)
            if state_match:
                self.state = state_match.group(1)
            
            angle_match = re.search(r'Angle\(ABCDXYZ\):([\d\.\-,]+)', response)
            if angle_match:
                angles_str = angle_match.group(1)
                self.angles = [float(a.strip()) for a in angles_str.split(',') if a.strip()]
                while len(self.angles) < 7:
                    self.angles.append(0.0)
            
            coord_match = re.search(r'Cartesian coordinate\(XYZ RxRyRz\):([\d\.\-,]+)', response)
            if coord_match:
                coords_str = coord_match.group(1)
                self.coordinates = [float(c.strip()) for c in coords_str.split(',') if c.strip()]
                while len(self.coordinates) < 6:
                    self.coordinates.append(0.0)
            
            pump_match = re.search(r'Pump PWM:(\d+)', response)
            if pump_match:
                self.pump_pwm = int(pump_match.group(1))
            
            valve_match = re.search(r'Valve PWM:(\d+)', response)
            if valve_match:
                self.valve_pwm = int(valve_match.group(1))
            
            mode_match = re.search(r'Motion_MODE:(\d+)', response)
            if mode_match:
                self.motion_mode = int(mode_match.group(1))
            
            return True
        except:
            return False
    
    def update_status(self):
        response = self.send_command("?")
        return self.parse_status(response)
    
    def home_individual(self):
        return self.send_command("$HH")
    
    def unlock(self):
        return self.send_command("$X")
    
    def go_to_axis(self, a1, a2, a3, a4, a5, a6, speed=2000):
        cmd = f"M21 G90 G01 X{a1} Y{a2} Z{a3} A{a4} B{a5} C{a6} F{speed}"
        return self.send_command(cmd)
    
    def go_to_zero(self):
        return self.go_to_axis(0, 0, 0, 0, 0, 0)

    def grip(self, pwm=1000):
        """그리퍼(펌프) 작동 - 물체를 잡음"""
        return self.send_command(f"M3S{pwm}")

    def release(self):
        """그리퍼 해제 - 공기 배출 후 펌프 PWM 0으로 초기화"""
        self.send_command("M7")    # 밸브 열어 흡착 해제
        time.sleep(0.5)
        return self.send_command("M3S0")  # PWM 0 설정 → 펌프 정지 + 레지스터 초기화


class ModbusGateway:
    def __init__(self, robot):
        self.robot = robot
        self.store = ModbusSlaveContext(
            hr=ModbusSequentialDataBlock(0, [0] * 50)
        )
        self.context = ModbusServerContext(slaves=self.store, single=True)
    
    def update_registers(self):
        scaled_angles = [int(a * 100) for a in self.robot.angles[:7]]
        self.context[0].setValues(3, 0, scaled_angles)
        
        scaled_coords = [int(c * 100) for c in self.robot.coordinates[:6]]
        self.context[0].setValues(3, 10, scaled_coords)
        
        state_map = {"Unknown": 0, "Idle": 1, "Run": 2, "Alarm": 3, "Home": 4}
        state_code = state_map.get(self.robot.state, 0)
        self.context[0].setValues(3, 20, [state_code])

        # 그리퍼 상태: HR 21=pump_pwm, HR 22=valve_pwm
        self.context[0].setValues(3, 21, [self.robot.pump_pwm, self.robot.valve_pwm])

        # HR 23=motion_mode
        self.context[0].setValues(3, 23, [self.robot.motion_mode])
    
    def run_server(self):
        print(f"[✓] Modbus 서버: 0.0.0.0:{MODBUS_PORT}")
        StartTcpServer(context=self.context, address=(MODBUS_IP, MODBUS_PORT))
    
    def start(self):
        threading.Thread(target=self.run_server, daemon=True).start()



def motion_thread(robot):
    """로봇 동작 스레드 (백그라운드)"""
    print("[i] 동작 스레드 시작")
    time.sleep(2)
    
    cycle = 0
    while True:
        cycle += 1
        print(f"\n>>> 동작 사이클 {cycle}")
        
        # 축1: 30도
        robot.go_to_axis(30, 0, 0, 0, 0, 0)
        time.sleep(3)

        # 그리퍼 조이기
        print("    [gripper] grip")
        robot.grip(pwm=1000)
        time.sleep(2)

        # 축1: -30도
        robot.go_to_axis(-30, 0, 0, 0, 0, 0)
        time.sleep(3)

        # 그리퍼 풀기
        print("    [gripper] release")
        robot.release()
        time.sleep(1)
        
        # 축2: 20도
        robot.go_to_axis(0, 20, 0, 0, 0, 0)
        time.sleep(3)
        
        # 원점
        robot.go_to_zero()
        time.sleep(3)


def print_status(robot):
    now = datetime.now().strftime("%H:%M:%S")
    state = robot.state[:4] if len(robot.state) > 4 else robot.state
    angles_str = " ".join([f"{a:>6.1f}" for a in robot.angles[:6]])
    coords_str = " ".join([f"{c:>7.1f}" for c in robot.coordinates[:6]])
    print(f"[{now}] [{state:^4}] {angles_str}  pump:{robot.pump_pwm:>4} valve:{robot.valve_pwm:>4}  mode:{robot.motion_mode}")
    print(f"{'':^12} XYZ/RxRyRz: {coords_str}")


def main():
    print("="*60)
    print(" Mirobot Gateway + 자동 동작")
    print("="*60)
    
    robot = MirobotSerial()
    if not robot.connect():
        return
    
    robot.update_status()
    print(f"[i] 상태: {robot.state}")
    
    if robot.state == "Alarm":
        print("[i] 홈 실행 중...")
        robot.unlock()
        time.sleep(0.5)
        robot.home_individual()
        
        for i in range(60):
            time.sleep(1)
            robot.update_status()
            if robot.state == "Idle":
                print(f"\n[✓] 홈 완료!")
                break
            print(f"\r    대기 {i+1}초...", end="", flush=True)
    
    # Modbus 서버 시작
    gateway = ModbusGateway(robot)
    gateway.start()
    time.sleep(1)
    
    # 동작 스레드 시작 (자동 데모 동작)
    # 주의: Navis 제어 시 기본 데모 모션과 충돌할 수 있으므로, 필요 시 이 스레드를 주석 처리하세요.
    motion = threading.Thread(target=motion_thread, args=(robot,), daemon=True)
    motion.start()
    
    # 모니터링 루프
    print("\n" + "-"*84)
    print(f"{'시간':^10} {'상태':^6} {'A1':>6} {'A2':>6} {'A3':>6} {'A4':>6} {'A5':>6} {'A6':>6}  {'pump':>5} {'valve':>5}  {'mode':>4}")
    print("-"*84)
    
    try:
        while True:
            robot.update_status()
            gateway.update_registers()
            print_status(robot)
            time.sleep(UPDATE_INTERVAL)
    except KeyboardInterrupt:
        print("\n\n[i] 종료")
    finally:
        robot.go_to_zero()
        time.sleep(2)
        robot.disconnect()


if __name__ == "__main__":
    main()