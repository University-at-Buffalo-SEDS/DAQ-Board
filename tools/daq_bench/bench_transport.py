"""Byte transports for the bench link: the ST-Link VCP (pyserial) and a pure
loopback for tests. The simulator lives in bench_sim.SimulatorTransport.

Interface: write(bytes), read(timeout_s) -> bytes (whatever arrived, possibly
empty), close().
"""
from __future__ import annotations

import threading
import time

BAUD = 115200

PYSERIAL_HINT = ("pyserial is required to talk to a board: `python3 -m pip install pyserial` "
                 "(or use --simulate)")


def _import_serial():
    try:
        import serial  # noqa: PLC0415 - imported only when a port is opened
    except ImportError:
        raise RuntimeError(PYSERIAL_HINT) from None
    return serial


def list_ports() -> list[tuple[str, str]]:
    """(device, description) of the serial ports the OS reports. Called only
    when the user asks (--list-ports); it does not open any port."""
    _import_serial()
    try:
        from serial.tools import list_ports as lp  # noqa: PLC0415
    except ImportError:
        raise RuntimeError(PYSERIAL_HINT) from None
    return [(p.device, p.description or "") for p in sorted(lp.comports(), key=lambda p: p.device)]


class SerialTransport:
    """USART1 through the ST-Link virtual COM port: 115200 8N1, no flow control."""

    def __init__(self, port: str, baud: int = BAUD) -> None:
        serial = _import_serial()
        self.name = port
        self._ser = serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                                  parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                  timeout=0.05, write_timeout=1.0, xonxoff=False, rtscts=False,
                                  dsrdtr=False)
        self._ser.reset_input_buffer()

    def write(self, data: bytes) -> None:
        self._ser.write(data)
        self._ser.flush()

    def read(self, timeout: float) -> bytes:
        self._ser.timeout = max(0.0, timeout)
        first = self._ser.read(1)
        if not first:
            return b""
        waiting = self._ser.in_waiting
        return first + (self._ser.read(waiting) if waiting else b"")

    def close(self) -> None:
        self._ser.close()


class LoopbackTransport:
    """Pure in-memory transport. With echo=True every byte written comes back
    (a TX-RX jumper); `inject` queues bytes as if the board had sent them.
    Everything written is kept in `written`."""

    name = "loopback"

    def __init__(self, echo: bool = True) -> None:
        self.echo = echo
        self.written = bytearray()
        self._rx = bytearray()
        self._cv = threading.Condition()
        self.closed = False

    def inject(self, data: bytes) -> None:
        with self._cv:
            self._rx += data
            self._cv.notify_all()

    def write(self, data: bytes) -> None:
        if self.closed:
            raise OSError("loopback closed")
        self.written += data
        if self.echo:
            self.inject(data)

    def read(self, timeout: float) -> bytes:
        end = time.monotonic() + max(0.0, timeout)
        with self._cv:
            while not self._rx:
                left = end - time.monotonic()
                if left <= 0:
                    return b""
                self._cv.wait(left)
            out = bytes(self._rx)
            self._rx.clear()
            return out

    def close(self) -> None:
        self.closed = True
