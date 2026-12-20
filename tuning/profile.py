"""整定配置 TOML 的加载与校验."""

from __future__ import annotations

import tomllib
from dataclasses import dataclass
from pathlib import Path

from tuning.metrics import CostWeights

_FIRMWARE_MAX_LINEAR_MPS = 0.3
_FIRMWARE_MAX_ANGULAR_RPS = 2.61799


@dataclass(frozen=True)
class Waypoint:
    at_s: float
    linear_mps: float
    angular_rps: float


@dataclass(frozen=True)
class Scenario:
    settle_s: float
    duration_s: float
    waypoints: tuple[Waypoint, ...]


@dataclass(frozen=True)
class PhaseSpec:
    name: str
    params: tuple[str, ...]
    inactive: dict[str, float]
    bounds: dict[str, tuple[float, float]]
    scenario: Scenario


@dataclass(frozen=True)
class SearchSettings:
    step_fraction: float = 0.15
    min_step_fraction: float = 0.04
    max_rounds: int = 3
    improvement_epsilon: float = 1.0e-4

    def __post_init__(self) -> None:
        if not 0.0 < self.min_step_fraction <= self.step_fraction <= 0.5:
            raise ValueError("require 0 < min_step_fraction <= step_fraction <= 0.5")
        if not 1 <= self.max_rounds <= 10:
            raise ValueError("max_rounds must lie in [1, 10]")
        if self.improvement_epsilon < 0.0:
            raise ValueError("improvement_epsilon must be non-negative")


@dataclass(frozen=True)
class TuningProfile:
    protocol_version: int
    telemetry_divider: int
    heartbeat_ms: int
    settle_s: float
    arm_timeout_s: float
    tilt_abort_deg: float
    weights: CostWeights
    search: SearchSettings
    phases: tuple[PhaseSpec, ...]


def _require_positive(value: object, name: str) -> float:
    number = float(value)
    if number <= 0.0:
        raise ValueError(f"{name} must be positive")
    return number


def _build_weights(config: object) -> CostWeights:
    if not isinstance(config, dict):
        raise ValueError("[cost] must be a table")
    allowed = set(CostWeights.__dataclass_fields__)
    unknown = set(config) - allowed
    if unknown:
        raise ValueError(f"unknown cost keys: {sorted(unknown)}")
    return CostWeights(**{key: float(value) for key, value in config.items()})


def _build_scenario(
    phase_name: str,
    table: dict[str, object],
    default_settle_s: float,
) -> Scenario:
    scenario_table = table.get("scenario")
    if not isinstance(scenario_table, dict):
        raise ValueError(f"phase {phase_name}: missing [scenario] table")
    allowed = {"duration_s", "settle_s"}
    unknown = set(scenario_table) - allowed
    if unknown:
        raise ValueError(f"phase {phase_name}: unknown scenario keys {sorted(unknown)}")
    duration_s = _require_positive(
        scenario_table.get("duration_s"), f"{phase_name}.scenario.duration_s"
    )
    if duration_s > 10.0:
        raise ValueError(f"phase {phase_name}: duration_s exceeds 10 s safety cap")
    settle_s = float(scenario_table.get("settle_s", default_settle_s))
    if settle_s < 0.0 or settle_s > 5.0:
        raise ValueError(f"phase {phase_name}: settle_s must lie in [0, 5]")

    raw_waypoints = table.get("waypoints")
    if not isinstance(raw_waypoints, list) or not raw_waypoints:
        raise ValueError(f"phase {phase_name}: at least one waypoint is required")
    waypoints: list[Waypoint] = []
    previous_at = -1.0
    for index, item in enumerate(raw_waypoints):
        if not isinstance(item, dict):
            raise ValueError(f"phase {phase_name}: waypoint {index} must be a table")
        required = {"at_s", "linear_mps", "angular_rps"}
        unknown = set(item) - required
        missing = required - set(item)
        if unknown or missing:
            raise ValueError(
                f"phase {phase_name}: waypoint {index} keys invalid, "
                f"unknown={sorted(unknown)}, missing={sorted(missing)}"
            )
        at_s = float(item["at_s"])
        linear_mps = float(item["linear_mps"])
        angular_rps = float(item["angular_rps"])
        if at_s < 0.0 or at_s > duration_s:
            raise ValueError(f"phase {phase_name}: waypoint {index} at_s out of range")
        if at_s < previous_at:
            raise ValueError(f"phase {phase_name}: waypoints must be sorted by at_s")
        if abs(linear_mps) > _FIRMWARE_MAX_LINEAR_MPS:
            raise ValueError(
                f"phase {phase_name}: linear command exceeds firmware limit"
            )
        if abs(angular_rps) > _FIRMWARE_MAX_ANGULAR_RPS:
            raise ValueError(
                f"phase {phase_name}: angular command exceeds firmware limit"
            )
        waypoints.append(Waypoint(at_s, linear_mps, angular_rps))
        previous_at = at_s
    return Scenario(settle_s, duration_s, tuple(waypoints))


def _build_phase(name: str, table: object, default_settle_s: float) -> PhaseSpec:
    if not isinstance(table, dict):
        raise ValueError(f"phase {name} must be a table")
    allowed = {"params", "inactive", "bounds", "abort_on_fall", "scenario", "waypoints"}
    unknown = set(table) - allowed
    if unknown:
        raise ValueError(f"phase {name}: unknown keys {sorted(unknown)}")

    raw_params = table.get("params")
    if not isinstance(raw_params, list) or not raw_params:
        raise ValueError(f"phase {name}: params must be a non-empty list")
    params = tuple(str(item) for item in raw_params)
    if len(set(params)) != len(params):
        raise ValueError(f"phase {name}: duplicate params")

    raw_bounds = table.get("bounds")
    if not isinstance(raw_bounds, dict) or set(raw_bounds) != set(params):
        raise ValueError(f"phase {name}: bounds keys must equal params")
    bounds: dict[str, tuple[float, float]] = {}
    for param in params:
        raw_low, raw_high = raw_bounds[param]
        low, high = float(raw_low), float(raw_high)
        if low <= 0.0 or high <= low:
            raise ValueError(
                f"phase {name}: log search requires 0 < lower < upper for {param}"
            )
        bounds[param] = (low, high)

    raw_inactive = table.get("inactive", {})
    if not isinstance(raw_inactive, dict):
        raise ValueError(f"phase {name}: inactive must be a table")
    inactive = {str(key): float(value) for key, value in raw_inactive.items()}
    if set(inactive) & set(params):
        raise ValueError(f"phase {name}: inactive must not contain active params")

    if not bool(table.get("abort_on_fall", True)):
        raise ValueError(f"phase {name}: abort_on_fall=false is not supported")

    scenario = _build_scenario(name, table, default_settle_s)
    return PhaseSpec(name, params, inactive, bounds, scenario)


def load_profile(path: str | Path) -> TuningProfile:
    data = tomllib.loads(Path(path).read_text(encoding="utf-8"))
    allowed_top = {
        "protocol_version",
        "telemetry_divider",
        "heartbeat_ms",
        "safety",
        "cost",
        "search",
        "phases",
    }
    unknown_top = set(data) - allowed_top
    if unknown_top:
        raise ValueError(f"unknown top-level keys: {sorted(unknown_top)}")

    protocol_version = int(data.get("protocol_version", 1))
    if protocol_version != 1:
        raise ValueError(f"unsupported protocol_version: {protocol_version}")
    telemetry_divider = int(data.get("telemetry_divider", 2))
    if not 1 <= telemetry_divider <= 10:
        raise ValueError("telemetry_divider must lie in [1, 10]")
    heartbeat_ms = int(data.get("heartbeat_ms", 100))
    if not 20 <= heartbeat_ms <= 500:
        raise ValueError("heartbeat_ms must lie in [20, 500]")

    safety = data.get("safety", {})
    if not isinstance(safety, dict):
        raise ValueError("[safety] must be a table")
    unknown = set(safety) - {"settle_s", "arm_timeout_s", "tilt_abort_deg"}
    if unknown:
        raise ValueError(f"unknown safety keys: {sorted(unknown)}")
    settle_s = float(safety.get("settle_s", 0.5))
    if settle_s < 0.0 or settle_s > 5.0:
        raise ValueError("safety.settle_s must lie in [0, 5]")
    arm_timeout_s = _require_positive(safety.get("arm_timeout_s", 2.0), "arm_timeout_s")
    tilt_abort_deg = _require_positive(
        safety.get("tilt_abort_deg", 20.0), "tilt_abort_deg"
    )
    if tilt_abort_deg >= 45.0:
        raise ValueError("tilt_abort_deg must be below the firmware 45 deg fall limit")

    weights = _build_weights(data.get("cost", {}))
    raw_search = data.get("search", {})
    if not isinstance(raw_search, dict):
        raise ValueError("[search] must be a table")
    search_keys = {
        "step_fraction",
        "min_step_fraction",
        "max_rounds",
        "improvement_epsilon",
    }
    unknown_search = set(raw_search) - search_keys
    if unknown_search:
        raise ValueError(f"unknown search keys: {sorted(unknown_search)}")
    search = SearchSettings(
        **{
            key: float(value) if key != "max_rounds" else int(value)
            for key, value in raw_search.items()
        }
    )

    raw_phases = data.get("phases")
    if not isinstance(raw_phases, dict) or not raw_phases:
        raise ValueError("[phases] must define at least one phase")
    phases = tuple(
        _build_phase(name, table, settle_s) for name, table in raw_phases.items()
    )
    return TuningProfile(
        protocol_version=protocol_version,
        telemetry_divider=telemetry_divider,
        heartbeat_ms=heartbeat_ms,
        settle_s=settle_s,
        arm_timeout_s=arm_timeout_s,
        tilt_abort_deg=tilt_abort_deg,
        weights=weights,
        search=search,
        phases=phases,
    )
