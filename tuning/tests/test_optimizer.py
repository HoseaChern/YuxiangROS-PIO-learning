from dataclasses import dataclass

import pytest

from tuning.optimizer import FallDuringTuning, search_phase
from tuning.profile import PhaseSpec, Scenario, SearchSettings, Waypoint


@dataclass
class FakeMetrics:
    score: float
    fallen: bool = False


@dataclass
class FakeOutcome:
    metrics: FakeMetrics
    reason: str = "stable"


def make_phase(*, params=("a", "b"), bounds=None, inactive=None) -> PhaseSpec:
    return PhaseSpec(
        name="phase",
        params=params,
        inactive=inactive or {"z": 0.0},
        bounds=bounds
        or {
            "a": (0.4, 2.5),
            "b": (0.8, 5.0),
        },
        scenario=Scenario(0.0, 1.0, (Waypoint(0.0, 0.0, 0.0),)),
    )


def test_search_improves_and_respects_inactive_parameters() -> None:
    phase = make_phase()
    seen: list[tuple[str, dict[str, float]]] = []

    def evaluate(gains: dict[str, float], label: str) -> FakeOutcome:
        assert gains["z"] == 0.0
        score = (gains["a"] - 1.3) ** 2 + (gains["b"] - 2.7) ** 2
        return FakeOutcome(FakeMetrics(score), "stable")

    def on_trial(phase_name, label, gains, outcome) -> None:
        seen.append((label, dict(gains)))

    result = search_phase(
        phase,
        {"a": 1.0, "b": 2.0, "z": 1.0},
        SearchSettings(step_fraction=0.25, min_step_fraction=0.05, max_rounds=4),
        evaluate,
        on_trial,
    )
    assert result.score < 0.05
    assert result.gains["a"] == pytest.approx(1.3, rel=0.25)
    assert result.gains["b"] == pytest.approx(2.7, rel=0.25)
    assert 0.4 <= result.gains["a"] <= 2.5
    assert 0.8 <= result.gains["b"] <= 5.0
    assert result.trials == len(seen)
    assert seen[0][0] == "base"
    assert all(gains["z"] == 0.0 for _, gains in seen)


def test_search_aborts_on_fall() -> None:
    phase = make_phase(bounds={"a": (0.5, 3.0), "b": (0.8, 5.0)})
    logged: list[FakeOutcome] = []

    def evaluate(gains: dict[str, float], label: str) -> FakeOutcome:
        if gains["a"] > 1.5:
            return FakeOutcome(FakeMetrics(1_000_000.0, True), "tilt_abort")
        return FakeOutcome(
            FakeMetrics((gains["a"] - 1.0) ** 2 + (gains["b"] - 2.0) ** 2)
        )

    def on_trial(phase_name, label, gains, outcome) -> None:
        logged.append(outcome)

    with pytest.raises(FallDuringTuning) as error:
        search_phase(
            phase,
            {"a": 1.4, "b": 2.0, "z": 0.0},
            SearchSettings(step_fraction=0.25, min_step_fraction=0.05, max_rounds=3),
            evaluate,
            on_trial,
        )
    assert error.value.outcome.metrics.fallen
    assert logged and logged[-1].metrics.fallen
