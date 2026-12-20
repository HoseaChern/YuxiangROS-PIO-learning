from collections import deque

import pytest

from tuning.link import DeviceError, TuneLink
from tuning.protocol import Reply, Telemetry
from tuning.session import RobotSession

TELEMETRY_LINE = "@T,3,120,1,1.00,-2.00,3.00,50.00,10,-5,60.0,14.3\n"


class FakeTransport:
    def __init__(self) -> None:
        self.rx: deque[bytes] = deque()
        self.writes: list[str] = []
        self.closed = False

    def push(self, line: str) -> None:
        self.rx.append(line.encode("ascii"))

    def write(self, data: bytes) -> None:
        line = data.decode("ascii").strip()
        self.writes.append(line)
        parts = line.split(",")
        command = parts[0]
        if command == "@PING":
            self.push("@PONG,42\n")
        elif command == "@INFO":
            self.push("@INFO,1,upright_kp,turn_kd\n")
        elif command == "@GET":
            if parts[1] == "upright_kp":
                self.push("[log] unrelated\n")
                self.push(TELEMETRY_LINE)
                self.push("@VAL,upright_kp,15\n")
            else:
                self.push("@ERR,UNKNOWN_PARAM,missing\n")
        elif command == "@SET" and float(parts[2]) > 60.0:
            self.push("@ERR,RANGE,upright_kp\n")
        elif command in {"@SET", "@ARM", "@CMD", "@STREAM", "@STOP"}:
            self.push(f"@OK,{command[1:]}\n")

    def readline(self, timeout: float) -> bytes:
        return self.rx.popleft() if self.rx else b""

    def close(self) -> None:
        self.closed = True


def make_session() -> tuple[RobotSession, FakeTransport]:
    transport = FakeTransport()
    return RobotSession(TuneLink(transport, request_timeout=0.05)), transport


def test_session_wraps_protocol_operations() -> None:
    session, transport = make_session()
    assert session.info() == ["upright_kp", "turn_kd"]
    assert session.ping() == 42
    assert session.get("upright_kp") == 15.0
    session.apply_gains({"upright_kp": 15.5, "turn_kd": 0.6})
    session.arm(True)
    session.command(0.06, 0.25)
    session.start_stream(2)
    session.stop_stream()
    session.stop()
    assert "@SET,upright_kp,15.5" in transport.writes
    assert "@ARM,1" in transport.writes
    assert "@CMD,0.06,0.25" in transport.writes
    assert "@STREAM,2" in transport.writes
    assert "@STOP" in transport.writes


def test_session_raises_device_errors() -> None:
    session, _ = make_session()
    with pytest.raises(DeviceError) as error:
        session.get("missing")
    assert error.value.code == "UNKNOWN_PARAM"
    with pytest.raises(DeviceError) as error:
        session.set("upright_kp", 99.0)
    assert error.value.code == "RANGE"


def test_link_skips_logs_pongs_and_returns_telemetry() -> None:
    link = TuneLink(FakeTransport(), request_timeout=0.05)
    link._transport.push("boot log\n")
    link._transport.push("@PONG,42\n")
    link._transport.push(TELEMETRY_LINE)
    sample = link.read_telemetry(0.05)
    assert isinstance(sample, Telemetry)
    assert sample.seq == 3
    assert sample.pwm_left == 10 and sample.pwm_right == -5


def test_link_surfaces_link_timeout_error_while_streaming() -> None:
    link = TuneLink(FakeTransport(), request_timeout=0.05)
    link._transport.push("@ERR,LINK_TIMEOUT,no host\n")
    with pytest.raises(DeviceError) as error:
        link.read_telemetry(0.05)
    assert error.value.code == "LINK_TIMEOUT"


def test_request_times_out_without_reply() -> None:
    transport = FakeTransport()

    def no_reply(data: bytes) -> None:
        transport.writes.append(data.decode().strip())

    transport.write = no_reply  # type: ignore[method-assign]
    link = TuneLink(transport, request_timeout=0.01)
    with pytest.raises(TimeoutError):
        link.request("PING", expect="PONG")


def test_parse_reply_contract_remains_reply() -> None:
    session, transport = make_session()
    link = session.link
    reply = link.request("PING", expect="PONG")
    assert reply == Reply("PONG", ("42",))
    assert transport.closed is False
