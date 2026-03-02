"""
Mirobot 외부 API 연동 예제
- Modbus로 로봇 상태 읽기
- 외부 API 호출
- 웹 서버에서 명령 받기

mirobot_gateway.py가 실행 중일 때 사용
"""

from pymodbus.client import ModbusTcpClient
import time
import json
# import requests  # 웹 API 사용 시 주석 해제

# ============ 설정 ============
GATEWAY_IP = "127.0.0.1"  # 같은 PC
GATEWAY_PORT = 5002

# 외부 API 설정 (예시)
API_URL = "https://your-api.com/robot"
# ==============================


class RobotClient:
    """Modbus를 통한 로봇 클라이언트"""
    
    def __init__(self, ip=GATEWAY_IP, port=GATEWAY_PORT):
        self.client = ModbusTcpClient(ip, port=port)
        self.connected = False
    
    def connect(self):
        self.connected = self.client.connect()
        return self.connected
    
    def disconnect(self):
        self.client.close()
    
    def get_angles(self):
        """각도 읽기"""
        result = self.client.read_holding_registers(address=0, count=7)
        if not result.isError():
            return [v / 100.0 for v in result.registers]
        return None
    
    def get_coordinates(self):
        """좌표 읽기"""
        result = self.client.read_holding_registers(address=10, count=6)
        if not result.isError():
            return [v / 100.0 for v in result.registers]
        return None
    
    def get_state(self):
        """상태 읽기"""
        result = self.client.read_holding_registers(address=20, count=1)
        if not result.isError():
            state_map = {0: "Unknown", 1: "Idle", 2: "Run", 3: "Alarm"}
            return state_map.get(result.registers[0], "Unknown")
        return None
    
    def get_all_data(self):
        """모든 데이터 읽기"""
        return {
            "angles": self.get_angles(),
            "coordinates": self.get_coordinates(),
            "state": self.get_state(),
            "timestamp": time.time()
        }


def example_data_logging():
    """예제 1: 데이터 로깅"""
    print("=== 데이터 로깅 예제 ===\n")
    
    robot = RobotClient()
    if not robot.connect():
        print("연결 실패!")
        return
    
    # 데이터 수집
    data_log = []
    
    for i in range(10):
        data = robot.get_all_data()
        data_log.append(data)
        print(f"[{i+1}] 각도: {data['angles']}")
        time.sleep(1)
    
    # JSON 파일로 저장
    with open("robot_log.json", "w") as f:
        json.dump(data_log, f, indent=2)
    
    print("\n로그 저장 완료: robot_log.json")
    robot.disconnect()


def example_condition_monitoring():
    """예제 2: 조건 모니터링"""
    print("=== 조건 모니터링 예제 ===\n")
    
    robot = RobotClient()
    if not robot.connect():
        print("연결 실패!")
        return
    
    print("축1 각도가 30도 이상이면 알림...")
    
    try:
        while True:
            angles = robot.get_angles()
            if angles and angles[0] > 30:
                print(f"⚠️  경고: 축1 각도 {angles[0]:.1f}° > 30°")
                # 여기에 API 호출, 알림 전송 등 추가 가능
                # requests.post(API_URL, json={"alert": "angle_exceeded"})
            
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    
    robot.disconnect()


def example_api_integration():
    """예제 3: 외부 API 연동 (의사 코드)"""
    print("=== 외부 API 연동 예제 ===\n")
    
    robot = RobotClient()
    if not robot.connect():
        print("연결 실패!")
        return
    
    print("외부 API와 연동 시뮬레이션...")
    
    for i in range(5):
        # 로봇 상태 읽기
        data = robot.get_all_data()
        
        # 외부 API로 전송 (실제 사용 시 주석 해제)
        # response = requests.post(API_URL, json=data)
        # print(f"API 응답: {response.status_code}")
        
        print(f"[{i+1}] 데이터 전송: {data['state']}, 각도[0]={data['angles'][0] if data['angles'] else 'N/A'}")
        
        # 외부 API에서 명령 받기 (실제 사용 시)
        # command = requests.get(f"{API_URL}/command").json()
        # if command.get("action") == "move":
        #     # 로봇 이동 명령 처리
        #     pass
        
        time.sleep(2)
    
    robot.disconnect()


def example_simple_flask_server():
    """예제 4: 간단한 웹 서버 (Flask)
    
    Flask 설치 필요: pip install flask
    """
    print("=== Flask 웹 서버 예제 코드 ===\n")
    
    code = '''
# flask_robot_server.py
from flask import Flask, jsonify
from pymodbus.client import ModbusTcpClient

app = Flask(__name__)

def get_robot_data():
    client = ModbusTcpClient("127.0.0.1", port=5002)
    client.connect()
    
    angles = client.read_holding_registers(address=0, count=7)
    coords = client.read_holding_registers(address=10, count=6)
    state = client.read_holding_registers(address=20, count=1)
    
    client.close()
    
    return {
        "angles": [v/100.0 for v in angles.registers] if not angles.isError() else None,
        "coordinates": [v/100.0 for v in coords.registers] if not coords.isError() else None,
        "state": state.registers[0] if not state.isError() else None
    }

@app.route("/robot/status")
def robot_status():
    return jsonify(get_robot_data())

@app.route("/robot/angles")
def robot_angles():
    data = get_robot_data()
    return jsonify({"angles": data["angles"]})

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=8080)
    
# 실행: python flask_robot_server.py
# 접속: http://localhost:8080/robot/status
'''
    print(code)


if __name__ == "__main__":
    print("실행할 예제를 선택하세요:\n")
    print("1. 데이터 로깅")
    print("2. 조건 모니터링")
    print("3. 외부 API 연동")
    print("4. Flask 웹 서버 코드 보기")
    print()
    
    choice = input("선택 (1-4): ")
    print()
    
    if choice == "1":
        example_data_logging()
    elif choice == "2":
        example_condition_monitoring()
    elif choice == "3":
        example_api_integration()
    elif choice == "4":
        example_simple_flask_server()
    else:
        print("잘못된 선택")
