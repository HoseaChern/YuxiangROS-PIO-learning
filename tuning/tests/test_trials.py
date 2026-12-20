import time

import pytest

from tuning.metrics import CostWeights
from tuning.profile import Scenario, Waypoint
from tuning.protocol import Telemetry
from tuning.trials import TrialAborted, TrialRunner


class FakeSession:
    def __init__(
        self,
        *,
        fail_arm: bool = False,
        fall_after: int | None = None,
        tilt_after: int | None = None,
    ) -> None:
        self.fail_arm = fail_arm
        self.fall_after = fall_after
        self.tilt_after = tilt_after
        self.streaming = False
        self.armed = False
        self.gains_history: list[dict[str, float]] = []
        self.commands: list[tuple[float, float]] = []
        self.arm_history: list[bool] = []
        self.heartbeats = 0
        self.waited_idle = False
        self.sample_count = 0
        self.timestamp_ms = 0
        self.last_linear = 0.0
        self.last_angular = 0.0

    def apply_gains(self, gains: dict[str, float]) -> None:
        self.gains_history.append(dict(gains))

    def command(self, linear_mps: float, angular_rps: float) -> None:
        self.commands.append((linear_mps, angular_rps))
        self.last_linear = linear_mps
        self.last_angular = angular_rps

    def start_stream(self, divider: int) -> None:
        self.streaming = True

    def stop_stream(self) -> None:
        self.streaming = False

    def arm(self, armed: bool) -> None:
        self.arm_history.append(armed)
        self.armed = armed

    def heartbeat(self) -> None:
        self.heartbeats += 1

    def wait_idle(self, timeout: float = 0.5) -> bool:
        self.waited_idle = True
        return True

    def next_telemetry(self, timeout: float = 0.2) -> Telemetry | None:
        if not self.streaming:
            return None
        time.sleep(0.002)
        self.timestamp_ms += 10
        running = self.armed and not self.fail_arm
        theta = 0.5
        if running:
            self.sample_count += 1
            if self.fall_after is not None and self.sample_count > self.fall_after:
                running = False
            if self.tilt_after is not None and self.sample_count > self.tilt_after:
                theta = 25.0
        return Telemetry(
            seq=self.sample_count,
            timestamp_ms=self.timestamp_ms,
            state=1 if running else 0,
            theta_deg=theta,
            omega_pitch_dps=0.0,
            omega_z_dps=0.0,
            speed_mm_s=self.last_linear * 1000.0,
            pwm_left=0,
            pwm_right=0,
            reference_speed_mm_s=self.last_linear * 1000.0,
            reference_omega_z_dps=self.last_angular * 57.2958,
        )


def make_runner(session: FakeSession, *, arm_timeout_s: float = 0.2) -> TrialRunner:
    return TrialRunner(
        session,  # type: ignore[arg-type]
        CostWeights(),
        telemetry_divider=2,
        heartbeat_ms=10,
        arm_timeout_s=arm_timeout_s,
        tilt_abort_deg=20.0,
    )


STABLE_SCENARIO = Scenario(
    settle_s=0.0,
    duration_s=0.03,
    waypoints=(Waypoint(0.0, 0.0, 0.0), Waypoint(0.01, 0.06, 0.0)),
)


def test_stable_trial_applies_gains_runs_waypoints_and_cleans_up() -> None:
    session = FakeSession()
    gains = {"upright_kp": 15.0, "turn_kd": 0.6}
    outcome = make_runner(session).run(gains, STABLE_SCENARIO)
    assert not outcome.metrics.fallen
    assert outcome.metrics.score < 100.0
    assert outcome.samples
    assert session.gains_history[0] == gains
    assert (0.06, 0.0) in session.commands
    assert session.commands[-1] == (0.0, 0.0)
    assert session.arm_history[0] is True
    assert session.arm_history[-1] is False
    assert session.waited_idle
    assert not session.streaming
    assert session.heartbeats >= 1


def test_fall_marks_trial_failed_and_still_disarms() -> None:
    session = FakeSession(fall_after=1)
    scenario = Scenario(0.0, 0.2, (Waypoint(0.0, 0.0, 0.0),))
    outcome = make_runner(session).run({"upright_kp": 15.0}, scenario)
    assert outcome.metrics.fallen
    assert outcome.reason == "fall"
    assert outcome.metrics.score > 1_000_000.0
    assert session.arm_history[-1] is False
    assert not session.streaming
    assert session.commands[-1] == (0.0, 0.0)


def test_tilt_abort_stops_before_firmware_fall_limit() -> None:
    session = FakeSession(tilt_after=1)
    scenario = Scenario(0.0, 0.2, (Waypoint(0.0, 0.0, 0.0),))
    outcome = make_runner(session).run({"upright_kp": 15.0}, scenario)
    assert outcome.metrics.fallen
    assert outcome.reason == "tilt_abort"
    assert session.arm_history[-1] is False
    assert not session.streaming


def test_arm_timeout_aborts_without_fake_fall_score() -> None:
    session = FakeSession(fail_arm=True)
    scenario = Scenario(0.0, 0.2, (Waypoint(0.0, 0.0, 0.0),))
    with pytest.raises(TrialAborted, match="arm timeout"):
        make_runner(session, arm_timeout_s=0.02).run({"upright_kp": 15.0}, scenario)
    assert session.arm_history[-1] is False
    assert not session.streaming
