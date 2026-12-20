"""标称化单步代价与 rollout 评价.

公式与倒地截断的单调性证明见 ``docs/design/08_auto_tuning.md`` 第 5 节.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass

from tuning.protocol import Telemetry


@dataclass(frozen=True)
class CostWeights:
    theta_tol_deg: float = 2.0
    theta_rate_tol_dps: float = 20.0
    speed_tol_mm_s: float = 20.0
    yaw_tol_dps: float = 15.0
    control_weight: float = 0.02
    fall_penalty: float = 1_000_000.0

    def __post_init__(self) -> None:
        for name in (
            "theta_tol_deg",
            "theta_rate_tol_dps",
            "speed_tol_mm_s",
            "yaw_tol_dps",
            "fall_penalty",
        ):
            if getattr(self, name) <= 0.0:
                raise ValueError(f"{name} must be positive")
        if self.control_weight < 0.0:
            raise ValueError("control_weight must be non-negative")


@dataclass(frozen=True)
class TrialMetrics:
    score: float
    fallen: bool
    samples: int
    duration_ms: float
    theta_rms_deg: float
    theta_rate_rms_dps: float
    speed_error_rms_mm_s: float
    yaw_error_rms_dps: float
    mean_abs_pwm: float
    mean_stage_cost: float
    executed_fraction: float

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def sample_cost(sample: Telemetry, weights: CostWeights) -> float:
    """单步标称化代价 $c_t$, 各项除以容差后量纲为 1."""
    control = 0.5 * (abs(sample.pwm_left) + abs(sample.pwm_right)) / 100.0
    theta_term = (sample.theta_deg / weights.theta_tol_deg) ** 2
    rate_term = (sample.omega_pitch_dps / weights.theta_rate_tol_dps) ** 2
    speed_term = (
        (sample.speed_mm_s - sample.reference_speed_mm_s) / weights.speed_tol_mm_s
    ) ** 2
    yaw_term = (
        (sample.omega_z_dps - sample.reference_omega_z_dps) / weights.yaw_tol_dps
    ) ** 2
    control_term = weights.control_weight * control**2
    return theta_term + rate_term + speed_term + yaw_term + control_term


def _rms(values: Sequence[float]) -> float:
    return math.sqrt(sum(value * value for value in values) / len(values))


def evaluate_trial(
    samples: Sequence[Telemetry],
    planned_duration_s: float,
    weights: CostWeights,
    *,
    fallen: bool,
) -> TrialMetrics:
    """按固定计划时长评价一次试次.

    稳定试次取执行段平均单步代价; 倒地试次取
    $J = w_f(1 + 1 - f) + f \\bar{c}$, 其中 $f$ 为倒地前已执行时长占比.
    因为 $w_f$ 远大于单步代价量级, 任意倒地都劣于任意稳定试次, 且倒地越早得分越高.
    """
    if not samples:
        raise ValueError("evaluate_trial requires at least one sample")
    if planned_duration_s <= 0.0:
        raise ValueError("planned_duration_s must be positive")

    costs = [sample_cost(sample, weights) for sample in samples]
    mean_stage = sum(costs) / len(costs)
    planned_ms = planned_duration_s * 1000.0
    span_ms = (samples[-1].timestamp_ms - samples[0].timestamp_ms) & 0xFFFFFFFF
    if fallen:
        executed_fraction = min(1.0, span_ms / planned_ms)
        remaining_fraction = 1.0 - executed_fraction
        score = weights.fall_penalty * (1.0 + remaining_fraction) + (
            executed_fraction * mean_stage
        )
    else:
        executed_fraction = 1.0
        score = mean_stage

    theta = [sample.theta_deg for sample in samples]
    theta_rate = [sample.omega_pitch_dps for sample in samples]
    speed_error = [
        sample.speed_mm_s - sample.reference_speed_mm_s for sample in samples
    ]
    yaw_error = [
        sample.omega_z_dps - sample.reference_omega_z_dps for sample in samples
    ]
    pwm = [0.5 * (abs(sample.pwm_left) + abs(sample.pwm_right)) for sample in samples]
    return TrialMetrics(
        score=score,
        fallen=fallen,
        samples=len(samples),
        duration_ms=float(span_ms),
        theta_rms_deg=_rms(theta),
        theta_rate_rms_dps=_rms(theta_rate),
        speed_error_rms_mm_s=_rms(speed_error),
        yaw_error_rms_dps=_rms(yaw_error),
        mean_abs_pwm=sum(pwm) / len(pwm),
        mean_stage_cost=mean_stage,
        executed_fraction=executed_fraction,
    )
