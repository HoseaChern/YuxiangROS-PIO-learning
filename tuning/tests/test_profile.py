from pathlib import Path

import pytest

from tuning.profile import load_profile

REPO_ROOT = Path(__file__).resolve().parents[2]


def test_default_profile_loads_and_stays_in_firmware_limits() -> None:
    profile = load_profile(REPO_ROOT / "configs" / "tuning" / "balance_online.toml")
    assert [phase.name for phase in profile.phases] == ["upright", "speed", "turn"]
    assert profile.telemetry_divider == 2
    assert profile.heartbeat_ms == 100
    assert 0.0 < profile.tilt_abort_deg < 45.0
    assert profile.phases[0].inactive["turn_kp"] == 0.0
    assert profile.phases[2].params == ("turn_kd",)
    for phase in profile.phases:
        for name in phase.params:
            low, high = phase.bounds[name]
            assert 0.0 < low < high


def _write_profile(tmp_path: Path, body: str) -> Path:
    path = tmp_path / "profile.toml"
    path.write_text(body, encoding="utf-8")
    return path


MINIMAL = """
[phases.upright]
params = ["upright_kp"]
bounds = { upright_kp = [1.0, 2.0] }
[phases.upright.scenario]
duration_s = 1.0
[[phases.upright.waypoints]]
at_s = 0.0
linear_mps = 0.0
angular_rps = 0.0
"""


def test_profile_rejects_overlapping_inactive(tmp_path: Path) -> None:
    path = _write_profile(
        tmp_path,
        MINIMAL.replace(
            'params = ["upright_kp"]',
            'params = ["upright_kp"]\ninactive = { upright_kp = 0.0 }',
        ),
    )
    with pytest.raises(ValueError, match="inactive"):
        load_profile(path)


def test_profile_rejects_command_above_firmware_limit(tmp_path: Path) -> None:
    path = _write_profile(
        tmp_path, MINIMAL.replace("linear_mps = 0.0", "linear_mps = 0.5")
    )
    with pytest.raises(ValueError, match="linear command"):
        load_profile(path)


def test_profile_rejects_disabling_abort_on_fall(tmp_path: Path) -> None:
    body = MINIMAL.replace(
        "bounds = { upright_kp = [1.0, 2.0] }",
        "bounds = { upright_kp = [1.0, 2.0] }\nabort_on_fall = false",
    )
    path = _write_profile(tmp_path, body)
    with pytest.raises(ValueError, match="abort_on_fall"):
        load_profile(path)
