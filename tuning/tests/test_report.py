from tuning.report import format_config_patch


def test_format_config_patch_outputs_ordered_cpp_constants() -> None:
    patch = format_config_patch(
        {
            "turn_kd": 0.65,
            "speed_ki": 0.00018125,
            "upright_kp": 15.0,
            "speed_kp": 0.03625,
            "upright_kd": 0.9,
            "turn_kp": 1.0,
        }
    )
    lines = patch.splitlines()
    assert lines[1] == "constexpr float UPRIGHT_KP = 15.0f;"
    assert lines[2] == "constexpr float UPRIGHT_KD = 0.9f;"
    assert lines[3] == "constexpr float SPEED_KP = 0.03625f;"
    assert lines[4] == "constexpr float SPEED_KI = 0.00018125f;"
    assert lines[5] == "constexpr float TURN_KP = 1.0f;"
    assert lines[6] == "constexpr float TURN_KD = 0.65f;"
