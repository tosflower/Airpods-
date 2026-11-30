"""Serial interface for the ESP32-C3 USB position servo."""

import os
import time

import serial


USB_ID = (0x303A, 0x1001)
BAUD_RATE = 115200
DEFAULT_LINUX_PORT = "/dev/ttyACM0"
REPLY_PREFIX = b"SERVO "


class ServoError(Exception):
    """The command could not be confirmed by the ESP32."""


class ServoSerial:
    """One serial session. Callers serialize access to this object."""

    def __init__(self, port, reply_timeout=2.0):
        self.port = port
        self.reply_timeout = reply_timeout
        self._serial = serial.Serial(baudrate=BAUD_RATE, timeout=0.05, write_timeout=1.0)
        if os.name == "posix":
            self._serial.exclusive = True
        self._serial.dtr = False
        self._serial.rts = False
        self._serial.port = port

    @property
    def is_open(self):
        return self._serial.is_open

    def open(self):
        if not self.is_open:
            try:
                self._serial.open()
            except (OSError, ValueError) as error:
                raise ServoError(f"无法打开 {self.port}（{error}）") from error

    def close(self):
        self._serial.close()

    def set_angle(self, angle):
        if type(angle) is not int or not 0 <= angle <= 180:
            raise ServoError("角度必须为 0–180 的整数")
        command = f"servo {angle}\n".encode("ascii")
        expected = f"OK {angle}".encode("ascii")
        self.open()
        try:
            self._serial.reset_input_buffer()
            if self._serial.write(command) != len(command):
                raise serial.SerialTimeoutException("串口写入不完整")
            self._await_reply(expected)
        except OSError as error:
            try:
                self.close()
            except OSError:
                pass
            raise ServoError(f"{self.port} 串口通信中断（{error}）") from error

    def _await_reply(self, expected):
        deadline = time.monotonic() + self.reply_timeout
        line = bytearray()
        while time.monotonic() < deadline:
            chunk = self._serial.read(min(max(self._serial.in_waiting, 1), 256))
            for byte in chunk:
                if byte == 10:  # LF, with an optional preceding CR
                    # The shared USB console can leave part of a log line before a reply.
                    _, marker, reply = line.rstrip(b"\r").rpartition(REPLY_PREFIX)
                    if marker and reply == expected:
                        return
                    if marker and (reply == b"ERROR" or reply.startswith(b"ERROR ")):
                        raise ServoError((REPLY_PREFIX + reply).decode("ascii", errors="replace"))
                    line.clear()
                else:
                    if len(line) == 512:
                        del line[:256]
                    line.append(byte)
        raise ServoError("等待固件回执超时，请检查 USB 接口和固件版本")
