import os
import subprocess
import sys

# Studio가 사용하는 python.exe 경로를 자동으로 찾아 설치를 시도합니다.
python_bin = sys.executable
try:
    print(f"설치 시작: {python_bin}")
    subprocess.check_call([python_bin, "-m", "pip", "install", "pyModbusTCP"])
    print("설치 성공! 이제 import pyModbusTCP를 사용할 수 있습니다.")
except Exception as e:
    print(f"설치 중 오류 발생: {e}")