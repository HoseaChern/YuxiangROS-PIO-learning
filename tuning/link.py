"""串口传输与协议请求/遥测读取层."""

from __future__ import annotations

import time
from typing import Protocol

from tuning.protocol import (
    Message,
    ProtocolError,
    Reply,
    Telemetry,
    encode_command,
    parse_line,
)


class DeviceError(RuntimeError):
    """固件以 ``@ERR`` 拒绝了请求或报告链路事件."""

    def __init__(self, code: str, detail: str = "") -> None:
        self.code = code
        self.detail = detail
        message = f"device error {code}"
        if detail:
            message += f": {detail}"
        super().__init__(message)


class Transport(Protocol):
    def write(self, data: bytes) -> None: ...

    def readline(self, timeout: float) -> bytes: ...

    def close(self) -> None: ...


class SerialTransport:
    """pyserial 适配器; 仅在真正连接硬件时导入 pyserial."""

    def __init__(
        self, port: str, baudrate: int = 115200, write_timeout: float = 1.0
    ) -> None:
        import serial

        self._serial = serial.Serial(
            port=port,
            baudrate=baudrate,
            timeout=0.05,
            write_timeout=write_timeout,
        )

    def write(self, data: bytes) -> None:
        self._serial.write(data)

    def readline(self, timeout: float) -> bytes:
        self._serial.timeout = timeout
        return bytes(self._serial.readline())

    def close(self) -> None:
        self._serial.close()


class TuneLink:
    """把传输层字节流转换为协议消息."""

    def __init__(self, transport: Transport, request_timeout: float = 1.0) -> None:
        self._transport = transport
        self._request_timeout = request_timeout

    def close(self) -> None:
        self._transport.close()

    def send_command(self, name: str, *args: object) -> None:
        self._transport.write(encode_command(name, *args).encode("ascii"))

    def heartbeat(self) -> None:
        self.send_command("PING")

    def read_message(self, timeout: float) -> Message | None:
        raw = self._transport.readline(max(0.0, timeout))
        if not raw:
            return None
        try:
            text = raw.decode("ascii", errors="ignore")
            return parse_line(text)
        except ProtocolError:
            return None

    def request(
        self,
        name: str,
        *args: object,
        expect: str,
        timeout: float | None = None,
    ) -> Reply:
        self.send_command(name, *args)
        deadline = time.monotonic() + (
            self._request_timeout if timeout is None else timeout
        )
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError(f"timeout waiting for {expect} after {name}")
            message = self.read_message(remaining)
            if not isinstance(message, Reply):
                continue
            if message.kind == "ERR":
                detail = message.args[1] if len(message.args) > 1 else ""
                raise DeviceError(
                    message.args[0] if message.args else "UNKNOWN", detail
                )
            if message.kind == expect:
                return message

    def read_telemetry(self, timeout: float) -> Telemetry | None:
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            message = self.read_message(remaining)
            if isinstance(message, Telemetry):
                return message
            if isinstance(message, Reply) and message.kind == "ERR":
                detail = message.args[1] if len(message.args) > 1 else ""
                raise DeviceError(
                    message.args[0] if message.args else "UNKNOWN", detail
                )
