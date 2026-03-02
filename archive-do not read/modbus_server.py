from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext, ModbusSequentialDataBlock
from pymodbus.server import StartTcpServer

MODBUS_IP   = "192.168.200.23"
MODBUS_PORT = 5002

store = ModbusSlaveContext(
    hr=ModbusSequentialDataBlock(0, [0] * 20)
)
context = ModbusServerContext(slaves=store, single=True)

print(f"Modbus 서버 시작: {MODBUS_IP}:{MODBUS_PORT}")
StartTcpServer(context=context, address=(MODBUS_IP, MODBUS_PORT))
