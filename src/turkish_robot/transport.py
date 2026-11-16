"""Serial connection utilities; opening a port never sends application bytes."""

import serial
from serial.tools.list_ports import comports


def ports() -> list:
    return sorted(comports(), key=lambda port: port.device)


def connect(port: str, baud: int) -> serial.Serial:
    # Set these before opening: many controllers wire DTR/RTS to reset/boot.
    # Some drivers can still briefly change their levels during open.
    connection = serial.Serial(port=None, baudrate=baud, timeout=0.1,
                               write_timeout=1, exclusive=True)
    connection.dtr = False
    connection.rts = False
    connection.port = port
    connection.open()
    return connection
