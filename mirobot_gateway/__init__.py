"""
mirobot_gateway
---------------
Mirobot Edge Gateway - Windows Laptop based robot data bridge.

Components:
  - mirobot_interface: Serial/WiFi communication with Mirobot
  - data_converter:    ASCII → int/float → Modbus 16-bit register format
  - modbus_server:     Modbus TCP server (port 5002) for Edge polling
  - llm_controller:    Claude/OpenAI natural language → joint command
  - state_manager:     Async shared state across all components
"""

__version__ = "1.0.0"
__author__ = "Mirobot Edge Gateway Team"
