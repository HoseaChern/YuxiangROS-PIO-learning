import json
import time
from collections import deque
from pathlib import Path

import pytest

import tuning.cli as cli

PARAM_BOUNDS = {
    "upright_kp": (0.0, 60.0),
    "upright_kd": (0.0, 5.0),
    "speed_kp": (0.0, 0.2),
    "speed_ki": (0.0, 0.02),
    "turn_kp": (0.0, 5.0),
    "turn_kd": (0.0, 4.0),
}
BASELINE = {
    "upright_kp": 15.0,
    "upright_kd": 0.9,
    "speed_kp": 0.03625,
    "speed_ki": 0.00018125,
    "turn_kp": 1.0,
    "turn_kd": 0.6,
}


class FakeDeviceTransport:
    def __init__(self) -> None:
        self.gains = dict(BASELINE)
        self.rx: deque[bytes] = deque()
        self.armed = False
        self.streaming = False
        self.linear = 0.0
        self.angular = 0.0
        self.seq = 0
        self.now_ms = 0
        self.next_sample_ms = 0.0
        self.closed = False
        self.arm_requests: list[bool] = []

    def _push(self, line: str) -> None:
        self.rx.append((line + "\n").encode("ascii"))

    def _telemetry(self) -> str:
        self.seq += 1
        self.now_ms += 10
        state = 1 if self.armed else 0
        speed = self.linear * 1000.0
        ref_yaw = self.angular * 57.2958
        return (
            f"@T,{self.seq},{self.now_ms},{state},0.10,0.00,0.00,"
            f"{speed:.1f},5,5,{speed:.1f},{ref_yaw:.1f}"
        )

    def write(self, data: bytes) -> None:
        parts = data.decode("ascii").strip().split(",")
        command = parts[0]
        if command == "@PING":
            self._push(f"@PONG,{self.now_ms}")
        elif command == "@INFO":
            self._push("@INFO,1," + ",".join(self.gains))
        elif command == "@GET":
            self._push(f"@VAL,{parts[1]},{self.gains[parts[1]]:.7g}")
        elif command == "@SET":
            name, value = parts[1], float(parts[2])
            low, high = PARAM_BOUNDS[name]
            if self.armed:
                self._push("@ERR,BUSY,set while running")
            elif not low <= value <= high:
                self._push(f"@ERR,RANGE,{name}")
            else:
                self.gains[name] = value
                self._push("@OK,SET")
        elif command == "@ARM":
            self.armed = parts[1] == "1"
            self.arm_requests.append(self.armed)
            if not self.armed:
                self.linear = 0.0
                self.angular = 0.0
            self._push("@OK,ARM")
        elif command == "@CMD":
            self.linear = float(parts[1])
            self.angular = float(parts[2])
            self._push("@OK,CMD")
        elif command == "@STREAM":
            divider = int(parts[1])
            self.streaming = divider > 0
            if self.streaming:
                self.next_sample_ms = time.monotonic()
            self._push("@OK,STREAM")
        elif command == "@STOP":
            self.armed = False
            self.streaming = False
            self.linear = 0.0
            self.angular = 0.0
            self._push("@OK,STOP")

    def readline(self, timeout: float) -> bytes:
        if self.rx:
            return self.rx.popleft()
        if self.streaming and time.monotonic() >= self.next_sample_ms:
            self._push(self._telemetry())
            self.next_sample_ms = time.monotonic() + 0.005
            return self.rx.popleft()
        time.sleep(min(max(timeout, 0.0), 0.002))
        return b""

    def close(self) -> None:
        self.closed = True


def _write_profile(tmp_path: Path) -> Path:
    path = tmp_path / "profile.toml"
    path.write_text(
        """
protocol_version = 1
telemetry_divider = 2
heartbeat_ms = 50

[safety]
settle_s = 0.0
arm_timeout_s = 0.2
tilt_abort_deg = 20.0

[cost]
theta_tol_deg = 2.0
theta_rate_tol_dps = 20.0
speed_tol_mm_s = 20.0
yaw_tol_dps = 15.0
control_weight = 0.02
fall_penalty = 1000000.0

[search]
step_fraction = 0.15
min_step_fraction = 0.04
max_rounds = 1
improvement_epsilon = 1.0e-4

[phases.upright]
params = ["upright_kp", "upright_kd"]
bounds = { upright_kp = [9.0, 22.0], upright_kd = [0.5, 1.4] }

[phases.upright.scenario]
duration_s = 0.05

[[phases.upright.waypoints]]
at_s = 0.0
linear_mps = 0.0
angular_rps = 0.0
""",
        encoding="utf-8",
    )
    return path


def test_tune_dry_run_does_not_arm_or_write(
    tmp_path: Path, monkeypatch, capsys
) -> None:
    device = FakeDeviceTransport()
    monkeypatch.setattr(cli, "SerialTransport", lambda port, baudrate: device)
    rc = cli.main(
        ["tune", "--port", "fake", "--profile", str(_write_profile(tmp_path))]
    )
    output = capsys.readouterr().out
    assert rc == 0
    assert "预演模式" in output
    assert device.arm_requests == []
    assert not device.streaming
    assert device.gains == pytest.approx(BASELINE)
    assert device.closed


def test_tune_execute_writes_logs_and_keeps_best_gains(
    tmp_path: Path, monkeypatch
) -> None:
    device = FakeDeviceTransport()
    monkeypatch.setattr(cli, "SerialTransport", lambda port, baudrate: device)
    run_dir = tmp_path / "run"
    rc = cli.main(
        [
            "tune",
            "--port",
            "fake",
            "--profile",
            str(_write_profile(tmp_path)),
            "--out",
            str(run_dir),
            "--execute",
        ]
    )
    assert rc == 0
    assert device.arm_requests[0] is True
    assert device.arm_requests[-1] is False
    assert not device.streaming
    assert device.closed
    trials = [
        json.loads(line)
        for line in (run_dir / "trials.jsonl").read_text(encoding="utf-8").splitlines()
    ]
    assert trials[0]["label"] == "base"
    assert trials[0]["samples"]
    summary = json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))
    assert summary["error"] is None
    assert summary["phases"][0]["phase"] == "upright"
    assert "constexpr float UPRIGHT_KP" in summary["cpp_patch"]


def test_info_and_monitor_commands(tmp_path: Path, monkeypatch, capsys) -> None:
    device = FakeDeviceTransport()
    monkeypatch.setattr(cli, "SerialTransport", lambda port, baudrate: device)
    assert cli.main(["info", "--port", "fake"]) == 0
    assert "upright_kp = 15" in capsys.readouterr().out

    device = FakeDeviceTransport()
    monkeypatch.setattr(cli, "SerialTransport", lambda port, baudrate: device)
    rc = cli.main(["monitor", "--port", "fake", "--seconds", "0.02"])
    output = capsys.readouterr().out
    assert rc == 0
    assert "timestamp_ms,state" in output
    assert not device.streaming
