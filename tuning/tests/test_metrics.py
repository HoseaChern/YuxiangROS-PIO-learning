import pytest

from tuning.metrics import CostWeights, evaluate_trial, sample_cost
from tuning.protocol import Telemetry


def make_sample(
    *,
    timestamp_ms: int = 0,
    state: int = 1,
    theta_deg: float = 0.0,
    omega_pitch_dps: float = 0.0,
    omega_z_dps: float = 0.0,
    speed_mm_s: float = 0.0,
    pwm_left: int = 0,
    pwm_right: int = 0,
    reference_speed_mm_s: float = 0.0,
    reference_omega_z_dps: float = 0.0,
) -> Telemetry:
    return Telemetry(
        seq=timestamp_ms // 10,
        timestamp_ms=timestamp_ms,
        state=state,
        theta_deg=theta_deg,
        omega_pitch_dps=omega_pitch_dps,
        omega_z_dps=omega_z_dps,
        speed_mm_s=speed_mm_s,
        pwm_left=pwm_left,
        pwm_right=pwm_right,
        reference_speed_mm_s=reference_speed_mm_s,
        reference_omega_z_dps=reference_omega_z_dps,
    )


def test_sample_cost_is_normalized_by_tolerances() -> None:
    weights = CostWeights()
    sample = make_sample(
        theta_deg=2.0,
        omega_pitch_dps=20.0,
        speed_mm_s=40.0,
        reference_speed_mm_s=20.0,
        omega_z_dps=25.0,
        reference_omega_z_dps=10.0,
        pwm_left=50,
        pwm_right=50,
    )
    assert sample_cost(sample, weights) == pytest.approx(
        1.0 + 1.0 + 1.0 + 1.0 + 0.02 * 0.25
    )


def test_yaw_error_enters_cost() -> None:
    weights = CostWeights()
    aligned = make_sample(omega_z_dps=30.0, reference_omega_z_dps=30.0)
    misaligned = make_sample(omega_z_dps=45.0, reference_omega_z_dps=30.0)
    assert sample_cost(aligned, weights) == 0.0
    assert sample_cost(misaligned, weights) == pytest.approx(1.0)


def test_fall_score_is_monotone_in_fall_time() -> None:
    weights = CostWeights()
    stable = evaluate_trial(
        [
            make_sample(timestamp_ms=0),
            make_sample(timestamp_ms=1000),
            make_sample(timestamp_ms=2000),
        ],
        planned_duration_s=2.0,
        weights=weights,
        fallen=False,
    )
    early = evaluate_trial(
        [make_sample(timestamp_ms=0), make_sample(timestamp_ms=500, state=0)],
        planned_duration_s=2.0,
        weights=weights,
        fallen=True,
    )
    late = evaluate_trial(
        [make_sample(timestamp_ms=0), make_sample(timestamp_ms=1500, state=0)],
        planned_duration_s=2.0,
        weights=weights,
        fallen=True,
    )
    assert stable.score == 0.0
    assert early.score > late.score > weights.fall_penalty > stable.score
    assert early.fallen and late.fallen and not stable.fallen


def test_short_fall_without_progress_is_penalized_most() -> None:
    weights = CostWeights()
    outcome = evaluate_trial(
        [make_sample(timestamp_ms=100, state=0)],
        planned_duration_s=2.0,
        weights=weights,
        fallen=True,
    )
    assert outcome.executed_fraction == 0.0
    assert outcome.score == pytest.approx(2.0 * weights.fall_penalty)


def test_evaluate_trial_requires_samples() -> None:
    with pytest.raises(ValueError):
        evaluate_trial([], 1.0, CostWeights(), fallen=False)
