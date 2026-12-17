"""Small helper to drive the firmware's serial console from scripts."""
from __future__ import annotations

import re
import time

import serial  # pyserial (installed with esptool)

PROMPT = "diffbot>"


class Console:
    def __init__(self, port: str, baud: int = 115200):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        # Keep EN/IO0 released: opening the port must not reset the board.
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

    def close(self) -> None:
        self.ser.close()

    def __enter__(self) -> "Console":
        return self

    def __exit__(self, *exc) -> None:
        self.close()

    def read_until(self, pattern: str, timeout: float) -> str:
        """Read until `pattern` (regex) appears in the output, or timeout."""
        buf = ""
        end = time.monotonic() + timeout
        rx = re.compile(pattern)
        while time.monotonic() < end:
            chunk = self.ser.read(4096).decode("utf-8", "replace")
            if chunk:
                buf += chunk
                if rx.search(buf):
                    return buf
        raise TimeoutError(f"no {pattern!r} within {timeout}s; got:\n{buf[-2000:]}")

    def command(self, line: str, timeout: float = 5.0, until: str | None = None) -> str:
        """Send a command line and return its output (up to the next prompt)."""
        self.ser.reset_input_buffer()
        self.ser.write(b"\r\n")
        time.sleep(0.05)
        self.ser.reset_input_buffer()
        self.ser.write(line.encode() + b"\r\n")
        out = self.read_until(until or re.escape(PROMPT), timeout)
        return out


def quote(arg: str) -> str:
    """Quote an argument for esp_console's argv splitter."""
    return '"' + arg.replace("\\", "\\\\").replace('"', '\\"') + '"'
