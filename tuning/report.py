"""把整定结果输出为可粘贴到 config.h 的 C++ 常量片段."""

from __future__ import annotations

from collections.abc import Mapping

CPP_CONSTANT = {
    "upright_kp": "UPRIGHT_KP",
    "upright_kd": "UPRIGHT_KD",
    "speed_kp": "SPEED_KP",
    "speed_ki": "SPEED_KI",
    "turn_kp": "TURN_KP",
    "turn_kd": "TURN_KD",
}
_ORDER = tuple(CPP_CONSTANT)


def _cpp_number(value: float) -> str:
    text = f"{float(value):.8g}"
    if "e" not in text and "E" not in text and "." not in text:
        text += ".0"
    return f"{text}f"


def format_config_patch(gains: Mapping[str, float]) -> str:
    lines = ["// 由 tuning 工具生成, 粘贴到 include/RobotConfig/config.h 对应常量"]
    for name in _ORDER:
        if name in gains:
            lines.append(
                f"constexpr float {CPP_CONSTANT[name]} = {_cpp_number(gains[name])};"
            )
    return "\n".join(lines)
