import time
import serial
from serial.tools import list_ports

class ArduinoLink:
    def __init__(self):
        self.ser = None
        self.buffer = ""

    @property
    def connected(self):
        return self.ser is not None and self.ser.is_open

    @staticmethod
    def ports():
        return [p.device for p in list_ports.comports()]

    def connect(self, port):
        self.disconnect()
        self.buffer = ""
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        time.sleep(2.0)  # Arduino Uno resets when serial opens; keep startup text.

    def disconnect(self):
        if self.ser:
            self.ser.close()
        self.ser = None
        self.buffer = ""

    def send(self, command):
        if not self.connected:
            raise RuntimeError("Arduino is not connected")
        self.ser.write((command.strip() + "\n").encode("ascii"))

    def read_lines(self):
        if not self.connected:
            return []
        self.buffer += self.ser.read(256).decode(errors="replace")
        result = []
        while "\n" in self.buffer:
            line, self.buffer = self.buffer.split("\n", 1)
            if line.strip():
                result.append(line.strip())
        return result
