from pymodbus.client import ModbusTcpClient
import time

client = ModbusTcpClient("192.168.200.23", port=5003)
client.connect()

for i in range(20):
    result = client.read_holding_registers(address=0, count=6)
    if not result.isError():
        print(f"IOA 값: {result.registers}")
    time.sleep(1)

client.close()