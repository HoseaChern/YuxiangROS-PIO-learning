"""一次真实硬件试次的执行器: 写参 -> 武装 -> 预稳 -> 指令时间表 -> 遥测 -> 评价."""

from __future__ import annotations

import time
from collections.abc import Mapping
from dataclasses import dataclass

from tuning.link import DeviceError
from tuning.metrics import CostWeights, TrialMetrics, evaluate_trial
from tuning.profile import Scenario
from tuning.protocol import Telemetry
from tuning.session import RobotSession


class TrialAborted(RuntimeError):
    """试次因链路、起控超时或遥测缺失而中止, 结果不可用于比较."""


@dataclass(frozen=True)
class TrialOutcome:
    gains: dict[str, float]
    metrics: TrialMetrics
    samples: tuple[Telemetry, ...]
    reason: str

    def to_dict(self) -> dict[str, object]:
        return {
            "gains": dict(self.gains),
            "reason": self.reason,
            "metrics": self.metrics.to_dict(),
            "samples": [sample.__dict__.copy() for sample in self.samples],
        }


class TrialRunner:
    def __init__(
        self,
        session: RobotSession,
        weights: CostWeights,
        *,
        telemetry_divider: int,
        heartbeat_ms: int,
        arm_timeout_s: float,
        tilt_abort_deg: float,
    ) -> None:
        if not 1 <= telemetry_divider <= 10:
            raise ValueError("telemetry_divider must lie in [1, 10]")
        if heartbeat_ms <= 0 or heartbeat_ms >= 1000:
            raise ValueError(
                "heartbeat_ms must lie in (0, 1000) so firmware watchdog holds"
            )
        if arm_timeout_s <= 0.0 or tilt_abort_deg <= 0.0:
            raise ValueError("timeouts and tilt limits must be positive")
        self._session = session
        self._weights = weights
        self._telemetry_divider = telemetry_divider
        self._heartbeat_s = heartbeat_ms / 1000.0
        self._arm_timeout_s = arm_timeout_s
        self._tilt_abort_deg = tilt_abort_deg
        self._next_heartbeat = 0.0

    def _heartbeat_if_due(self) -> None:
        now = time.monotonic()
        if now >= self._next_heartbeat:
            self._session.heartbeat()
            self._next_heartbeat = now + self._heartbeat_s

    def _read_until(self, deadline: float) -> Telemetry | None:
        while True:
            now = time.monotonic()
            if now >= deadline:
                return None
            self._heartbeat_if_due()
            sample = self._session.next_telemetry(min(0.05, deadline - now))
            if sample is not None:
                return sample

    def _wait_running(self, deadline: float) -> Telemetry | None:
        while True:
            sample = self._read_until(deadline)
            if sample is None:
                return None
            if sample.state == 1:
                return sample

    def _safe_arm_off(self) -> None:
        try:
            self._session.arm(False)
        except Exception:
            pass

    def _safe_finish(self) -> None:
        actions = (
            lambda: self._session.command(0.0, 0.0),
            lambda: self._session.arm(False),
            lambda: self._session.wait_idle(0.3),
            lambda: self._session.stop_stream(),
        )
        for action in actions:
            try:
                action()
            except Exception:
                pass

    def run(self, gains: Mapping[str, float], scenario: Scenario) -> TrialOutcome:
        self._session.apply_gains(gains)
        self._session.command(0.0, 0.0)
        self._session.start_stream(self._telemetry_divider)
        self._next_heartbeat = time.monotonic()
        samples: list[Telemetry] = []
        fallen = False
        reason = "stable"
        try:
            self._session.arm(True)
            first = self._wait_running(time.monotonic() + self._arm_timeout_s)
            if first is None:
                raise TrialAborted(
                    "arm timeout: hold the robot upright within the 8 deg arm window"
                )

            settle_deadline = time.monotonic() + scenario.settle_s
            while True:
                if time.monotonic() >= settle_deadline:
                    break
                sample = self._read_until(settle_deadline)
                if sample is None:
                    break
                if sample.state == 0:
                    fallen = True
                    reason = "fall_during_settle"
                    samples.append(sample)
                    break
                if abs(sample.theta_deg) >= self._tilt_abort_deg:
                    self._safe_arm_off()
                    fallen = True
                    reason = "tilt_abort_during_settle"
                    samples.append(sample)
                    break

            if not fallen:
                start = time.monotonic()
                end = start + scenario.duration_s
                waypoint_index = 0
                while True:
                    now = time.monotonic()
                    elapsed = now - start
                    if elapsed >= scenario.duration_s:
                        break
                    while (
                        waypoint_index < len(scenario.waypoints)
                        and elapsed >= scenario.waypoints[waypoint_index].at_s
                    ):
                        waypoint = scenario.waypoints[waypoint_index]
                        self._session.command(waypoint.linear_mps, waypoint.angular_rps)
                        waypoint_index += 1
                    sample = self._read_until(end)
                    if sample is None:
                        break
                    if sample.state == 0:
                        fallen = True
                        reason = "fall"
                        samples.append(sample)
                        break
                    if abs(sample.theta_deg) >= self._tilt_abort_deg:
                        self._safe_arm_off()
                        fallen = True
                        reason = "tilt_abort"
                        samples.append(sample)
                        break
                    samples.append(sample)
        except DeviceError as exc:
            raise TrialAborted(f"device error during trial: {exc}") from exc
        finally:
            self._safe_finish()

        if not samples:
            raise TrialAborted("no telemetry samples collected during trial")
        metrics = evaluate_trial(
            samples,
            scenario.duration_s,
            self._weights,
            fallen=fallen,
        )
        return TrialOutcome(dict(gains), metrics, tuple(samples), reason)
