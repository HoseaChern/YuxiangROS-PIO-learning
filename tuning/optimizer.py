"""分阶段对数空间坐标模式搜索.

优化器只依赖目标函数回调, 不依赖串口、固件或具体参数物理含义; 参数与边界全部来自
``PhaseSpec``, 因而新增可调参数不需要修改优化器.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Protocol

from tuning.metrics import TrialMetrics
from tuning.profile import PhaseSpec, SearchSettings


class OutcomeLike(Protocol):
    metrics: TrialMetrics
    reason: str


Evaluate = Callable[[dict[str, float], str], OutcomeLike]
OnTrial = Callable[[str, str, dict[str, float], OutcomeLike], None]


@dataclass(frozen=True)
class PhaseResult:
    gains: dict[str, float]
    score: float
    trials: int


class FallDuringTuning(RuntimeError):
    """试次倒地或触发倾角中止; 调用方必须停止整定并恢复基线参数."""

    def __init__(
        self,
        phase: str,
        label: str,
        gains: dict[str, float],
        outcome: OutcomeLike,
    ) -> None:
        self.phase = phase
        self.label = label
        self.gains = gains
        self.outcome = outcome
        detail = outcome.reason or "fall"
        super().__init__(f"phase {phase} trial {label} failed: {detail}")


def _is_better(score: float, reference: float, epsilon: float) -> bool:
    tolerance = epsilon * max(1.0, abs(reference))
    return score < reference - tolerance


def _stepped_value(
    value: float,
    sign: int,
    fraction: float,
    lower: float,
    upper: float,
) -> float:
    if value <= 0.0:
        raise ValueError("log-space search requires positive current values")
    candidate = value * math.exp(sign * fraction)
    return min(max(candidate, lower), upper)


def search_phase(
    phase: PhaseSpec,
    state: Mapping[str, float],
    settings: SearchSettings,
    evaluate: Evaluate,
    on_trial: OnTrial,
) -> PhaseResult:
    """在相位隔离参数下搜索 ``phase.params``.

    ``state`` 保存全部参数的当前最优值; 相位内固定项先被 ``phase.inactive`` 覆盖.
    每次评估都是真实试次, 包括被拒绝的候选与首个基线试次.
    """
    current = dict(state)
    current.update(phase.inactive)

    def run_trial(gains: dict[str, float], label: str) -> OutcomeLike:
        outcome = evaluate(gains, label)
        on_trial(phase.name, label, gains, outcome)
        if outcome.metrics.fallen:
            raise FallDuringTuning(phase.name, label, gains, outcome)
        return outcome

    current_score = run_trial(current, "base").metrics.score
    trial_count = 1
    step = settings.step_fraction

    for round_index in range(settings.max_rounds):
        if step < settings.min_step_fraction:
            break
        improved_any = False
        for name in phase.params:
            lower, upper = phase.bounds[name]
            best_gains: dict[str, float] | None = None
            best_score = current_score
            for sign in (-1, 1):
                candidate = dict(current)
                candidate[name] = _stepped_value(
                    current[name], sign, step, lower, upper
                )
                if math.isclose(candidate[name], current[name], rel_tol=1e-12):
                    continue
                label = f"r{round_index + 1}_{name}_{'up' if sign > 0 else 'down'}"
                outcome = run_trial(candidate, label)
                trial_count += 1
                if _is_better(
                    outcome.metrics.score, best_score, settings.improvement_epsilon
                ):
                    best_gains = candidate
                    best_score = outcome.metrics.score
            if best_gains is not None:
                current = best_gains
                current_score = best_score
                improved_any = True
        if not improved_any:
            step *= 0.5

    active = {name: current[name] for name in phase.params}
    return PhaseResult(active, current_score, trial_count)
