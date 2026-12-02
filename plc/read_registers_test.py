

from pymodbus.client import ModbusTcpClient

client = ModbusTcpClient("127.0.0.1", port=5020)

try:
    if not client.connect():
        raise ConnectionError("No se pudo conectar")

    values = [4321, 8765, 200]

    result = client.write_registers(
        address=100,
        values=values,
        device_id=255
    )

    if result.isError():
        print("Error:", result)
    else:
        print("Registros enviados:", values)

finally:
    client.close()

