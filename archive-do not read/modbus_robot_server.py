"""
Mirobot Modbus TCP 제어 및 게이트웨이
- Studio IOA를 통해 로봇 제어
- 실시간 데이터 읽기
- 외부 시스템용 Modbus 서버 제공
"""

from pymodbus.client import ModbusTcpClient
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext, ModbusSequentialDataBlock
from pymodbus.server import StartTcpServer
import threading
import time
from datetime import datetime

# ============ 설정 ============
# Studio IOA 연결 (클라이언트)
IOA_IP = "192.168.200.23"
IOA_PORT = 5003

# 외부 시스템용 Modbus 서버
SERVER_IP = "0.0.0.0"
SERVER_PORT = 5002

# 업데이트 주기
UPDATE_INTERVAL = 0.5
# ==============================


class MirobotController:
    """Studio IOA를 통한 Mirobot 제어 클래스"""
    
    def __init__(self, ioa_ip=IOA_IP, ioa_port=IOA_PORT):
        self.ioa_ip = ioa_ip
        self.ioa_port = ioa_port
        self.client = None
        self.connected = False
        
        # 현재 상태
        self.current_angles = [0.0] * 6
        self.current_position = [0.0] * 6  # X, Y, Z, A, B, C
        
    def connect(self):
        """IOA 서버에 연결"""
        try:
            self.client = ModbusTcpClient(self.ioa_ip, port=self.ioa_port)
            self.connected = self.client.connect()
            if self.connected:
                print(f"[✓] IOA 연결 성공: {self.ioa_ip}:{self.ioa_port}")
            else:
                print(f"[✗] IOA 연결 실패: {self.ioa_ip}:{self.ioa_port}")
            return self.connected
        except Exception as e:
            print(f"[✗] IOA 연결 에러: {e}")
            return False
    
    def disconnect(self):
        """연결 해제"""
        if self.client:
            self.client.close()
            self.connected = False
            print("[✓] IOA 연결 해제")
    
    def read_angles(self):
        """현재 각도 읽기 (6축)"""
        if not self.connected:
            return None
        try:
            # IOA Holding Register에서 각도 읽기
            # 레지스터 주소는 Studio IOA 설정에 따라 다를 수 있음
            result = self.client.read_holding_registers(address=0, count=6)
            if not result.isError():
                # 스케일 변환 (×100 되어있으면 ÷100)
                self.current_angles = [val / 100.0 for val in result.registers]
                return self.current_angles
        except Exception as e:
            print(f"[!] 각도 읽기 실패: {e}")
        return None
    
    def read_position(self):
        """현재 위치 읽기 (X, Y, Z, A, B, C)"""
        if not self.connected:
            return None
        try:
            # 위치 데이터는 보통 다른 레지스터 주소에 있음
            result = self.client.read_holding_registers(address=10, count=6)
            if not result.isError():
                self.current_position = [val / 100.0 for val in result.registers]
                return self.current_position
        except Exception as e:
            print(f"[!] 위치 읽기 실패: {e}")
        return None
    
    def write_angles(self, angles):
        """각도 명령 쓰기 (6축)
        
        Args:
            angles: [axis1, axis2, axis3, axis4, axis5, axis6] in degrees
        """
        if not self.connected:
            return False
        try:
            # 스케일 변환 (×100)
            scaled = [int(a * 100) for a in angles]
            # Holding Register에 쓰기
            result = self.client.write_registers(address=0, values=scaled)
            if not result.isError():
                print(f"[✓] 각도 명령 전송: {angles}")
                return True
        except Exception as e:
            print(f"[✗] 각도 쓰기 실패: {e}")
        return False
    
    def write_position(self, position):
        """위치 명령 쓰기 (X, Y, Z, A, B, C)
        
        Args:
            position: [x, y, z, a, b, c] in mm/degrees
        """
        if not self.connected:
            return False
        try:
            scaled = [int(p * 100) for p in position]
            result = self.client.write_registers(address=10, values=scaled)
            if not result.isError():
                print(f"[✓] 위치 명령 전송: {position}")
                return True
        except Exception as e:
            print(f"[✗] 위치 쓰기 실패: {e}")
        return False
    
    def go_home(self):
        """원점 복귀"""
        return self.write_angles([0, 0, 0, 0, 0, 0])
    
    def move_axis(self, axis, angle):
        """단일 축 이동
        
        Args:
            axis: 0-5 (축 번호)
            angle: 각도 (degrees)
        """
        angles = self.current_angles.copy()
        angles[axis] = angle
        return self.write_angles(angles)


class ModbusGateway:
    """외부 시스템용 Modbus TCP 서버"""
    
    def __init__(self, controller, server_ip=SERVER_IP, server_port=SERVER_PORT):
        self.controller = controller
        self.server_ip = server_ip
        self.server_port = server_port
        
        # Modbus 데이터 저장소
        self.store = ModbusSlaveContext(
            hr=ModbusSequentialDataBlock(0, [0] * 50)
        )
        self.context = ModbusServerContext(slaves=self.store, single=True)
        
        self.running = False
    
    def update_registers(self):
        """IOA에서 읽은 데이터를 로컬 레지스터에 업데이트"""
        angles = self.controller.read_angles()
        if angles:
            scaled = [int(a * 100) for a in angles]
            self.context[0].setValues(3, 0, scaled)
        
        position = self.controller.read_position()
        if position:
            scaled = [int(p * 100) for p in position]
            self.context[0].setValues(3, 10, scaled)
    
    def run_server(self):
        """Modbus 서버 실행 (백그라운드)"""
        print(f"[✓] 외부 Modbus 서버 시작: {self.server_ip}:{self.server_port}")
        StartTcpServer(context=self.context, address=(self.server_ip, self.server_port))
    
    def start(self):
        """게이트웨이 시작"""
        # 서버 스레드 시작
        server_thread = threading.Thread(target=self.run_server, daemon=True)
        server_thread.start()
        
        self.running = True
        
        # 데이터 업데이트 루프
        while self.running:
            self.update_registers()
            time.sleep(UPDATE_INTERVAL)
    
    def stop(self):
        """게이트웨이 중지"""
        self.running = False


def print_status(controller):
    """상태 출력"""
    print("\n" + "="*60)
    print(f" 시간: {datetime.now().strftime('%H:%M:%S')}")
    print("="*60)
    
    angles = controller.current_angles
    print(f" 각도: A1={angles[0]:>7.2f}° A2={angles[1]:>7.2f}° A3={angles[2]:>7.2f}°")
    print(f"       A4={angles[3]:>7.2f}° A5={angles[4]:>7.2f}° A6={angles[5]:>7.2f}°")
    
    pos = controller.current_position
    print(f" 위치: X={pos[0]:>7.2f}  Y={pos[1]:>7.2f}  Z={pos[2]:>7.2f}")
    print(f"       A={pos[3]:>7.2f}  B={pos[4]:>7.2f}  C={pos[5]:>7.2f}")
    print("-"*60)


def main():
    """메인 실행"""
    print("="*60)
    print(" Mirobot Modbus TCP Controller")
    print("="*60)
    print(f" IOA 서버: {IOA_IP}:{IOA_PORT}")
    print(f" 외부 서버: {SERVER_IP}:{SERVER_PORT}")
    print("="*60)
    
    # 1. 컨트롤러 생성 및 연결
    controller = MirobotController()
    if not controller.connect():
        print("\n[!] Studio IOA가 실행 중인지 확인하세요.")
        print("    - Studio 실행")
        print("    - 로봇 연결")
        print("    - IOA → 'IOA and WLKATA' 선택 → Apply → Save")
        return
    
    # 2. 게이트웨이 시작 (백그라운드)
    gateway = ModbusGateway(controller)
    gateway_thread = threading.Thread(target=gateway.start, daemon=True)
    gateway_thread.start()
    
    time.sleep(1)
    
    # 3. 메인 루프 - 예제 동작
    try:
        print("\n[i] 실시간 모니터링 시작 (Ctrl+C로 종료)")
        print("[i] 외부 시스템은 포트 5002로 연결 가능\n")
        
        while True:
            # 데이터 읽기
            controller.read_angles()
            controller.read_position()
            
            # 상태 출력
            print_status(controller)
            
            time.sleep(1)
            
    except KeyboardInterrupt:
        print("\n\n[i] 종료 중...")
    finally:
        gateway.stop()
        controller.disconnect()
        print("[✓] 완료")


if __name__ == "__main__":
    main()