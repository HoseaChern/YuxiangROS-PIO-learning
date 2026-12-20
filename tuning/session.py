"""上位机机器人会话: 把协议请求封装为有语义的操作."""

from __future__ import annotations

import time
from collections.abc import Mapping

from tuning.link import DeviceError, TuneLink
from tuning.protocol import PROTOCOL_VERSION, Telemetry


class RobotSession:
    def __init__(self, link: TuneLink) -> None:
        self.link = link

    def info(self) -> list[str]:
        reply = self.link.request("INFO", expect="INFO")
        if len(reply.args) < 1:
            raise RuntimeError("malformed INFO reply")
        version = int(reply.args[0])
        if version != PROTOCOL_VERSION:
            raise RuntimeError(
                f"protocol version mismatch: device={version}, host={PROTOCOL_VERSION}"
            )
        return list(reply.args[1:])

    def ping(self) -> int:
        reply = self.link.request("PING", expect="PONG")
        if len(reply.args) != 1:
            raise RuntimeError("malformed PONG reply")
        return int(reply.args[0])

    def get(self, name: str) -> float:
        reply = self.link.request("GET", name, expect="VAL")
        if len(reply.args) != 2 or reply.args[0] != name:
            raise RuntimeError(f"malformed VAL reply for {name}: {reply.args!r}")
        return float(reply.args[1])

    def set(self, name: str, value: float) -> None:
        # 状态快照每 5 ms 更新; STOP 后立即 SET 可能短暂返回 BUSY, 短重试消除竞态
        deadline = time.monotonic() + 0.25
        while True:
            try:
                self.link.request("SET", name, float(value), expect="OK")
                return
            except DeviceError as exc:
                if exc.code != "BUSY" or time.monotonic() >= deadline:
                    raise
                time.sleep(0.01)

    def read_gains(self, names: list[str] | tuple[str, ...]) -> dict[str, float]:
        return {name: self.get(name) for name in names}

    def apply_gains(self, gains: Mapping[str, float]) -> None:
        for name, value in gains.items():
            self.set(name, float(value))

    def arm(self, armed: bool) -> None:
        self.link.request("ARM", 1 if armed else 0, expect="OK")

    def command(self, linear_mps: float, angular_rps: float) -> None:
        self.link.request("CMD", float(linear_mps), float(angular_rps), expect="OK")

    def start_stream(self, divider: int) -> None:
        self.link.request("STREAM", int(divider), expect="OK")

    def stop_stream(self) -> None:
        self.link.request("STREAM", 0, expect="OK")

    def stop(self) -> None:
        self.link.request("STOP", expect="OK")

    def heartbeat(self) -> None:
        self.link.heartbeat()

    def next_telemetry(self, timeout: float = 0.2) -> Telemetry | None:
        return self.link.read_telemetry(timeout)

    def wait_idle(self, timeout: float = 0.5) -> bool:
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            sample = self.next_telemetry(remaining)
            if sample is not None and sample.state == 0:
                return True

    def __enter__(self) -> RobotSession:
        return self

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        try:
            self.stop()
        except Exception:
            pass
        self.link.close()
