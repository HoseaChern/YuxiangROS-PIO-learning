"""有线串口整定协议 v1 的编解码.

协议只由 ASCII 行组成, 不依赖固件头文件或控制律实现; 固件端服务见
``lib/AutoTuneSerial``, 契约见 ``docs/design/08_auto_tuning.md``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

PROTOCOL_VERSION = 1


class ProtocolError(ValueError):
    """协议行格式不合法."""


def _format_arg(value: object) -> str:
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ProtocolError(f"non-finite numeric argument: {value!r}")
        return f"{value:.7g}"
    text = str(value)
    if not text or any(ch in text for ch in ",@\r\n"):
        raise ProtocolError(f"invalid text argument: {text!r}")
    return text


def encode_command(name: str, *args: object) -> str:
    """把一条上位机命令编码为以 LF 结尾的 ASCII 行."""
    if not name or not name.replace("_", "").isalnum():
        raise ProtocolError(f"invalid command name: {name!r}")
    tokens = [f"@{name}", *(_format_arg(arg) for arg in args)]
    return ",".join(tokens) + "\n"


@dataclass(frozen=True)
class Telemetry:
    """固件控制任务的一拍观测快照."""

    seq: int
    timestamp_ms: int
    state: int
    theta_deg: float
    omega_pitch_dps: float
    omega_z_dps: float
    speed_mm_s: float
    pwm_left: int
    pwm_right: int
    reference_speed_mm_s: float
    reference_omega_z_dps: float

    @property
    def running(self) -> bool:
        return self.state == 1


@dataclass(frozen=True)
class Reply:
    """非遥测应答, kind 为 PONG/INFO/VAL/OK/ERR 之一."""

    kind: str
    args: tuple[str, ...] = ()


Message = Telemetry | Reply
_REPLY_KINDS = frozenset({"PONG", "INFO", "VAL", "OK", "ERR"})


def _parse_int(token: str, field: str) -> int:
    try:
        return int(token)
    except ValueError as exc:
        raise ProtocolError(f"invalid integer in {field}: {token!r}") from exc


def _parse_float(token: str, field: str) -> float:
    try:
        value = float(token)
    except ValueError as exc:
        raise ProtocolError(f"invalid float in {field}: {token!r}") from exc
    if not math.isfinite(value):
        raise ProtocolError(f"non-finite float in {field}: {token!r}")
    return value


def parse_line(raw: str) -> Message | None:
    """解析固件输出的一行.

    非 ``@`` 开头的日志行返回 ``None``; 未知 ``@`` 行返回 ``None``;
    格式错误的已知帧抛出 ``ProtocolError``.
    """
    text = raw.strip()
    if not text.startswith("@"):
        return None
    parts = text.split(",")
    tag = parts[0][1:]
    if tag == "T":
        if len(parts) != 12:
            raise ProtocolError(f"telemetry expects 11 fields, got {len(parts) - 1}")
        return Telemetry(
            seq=_parse_int(parts[1], "seq"),
            timestamp_ms=_parse_int(parts[2], "timestamp_ms"),
            state=_parse_int(parts[3], "state"),
            theta_deg=_parse_float(parts[4], "theta_deg"),
            omega_pitch_dps=_parse_float(parts[5], "omega_pitch_dps"),
            omega_z_dps=_parse_float(parts[6], "omega_z_dps"),
            speed_mm_s=_parse_float(parts[7], "speed_mm_s"),
            pwm_left=_parse_int(parts[8], "pwm_left"),
            pwm_right=_parse_int(parts[9], "pwm_right"),
            reference_speed_mm_s=_parse_float(parts[10], "reference_speed_mm_s"),
            reference_omega_z_dps=_parse_float(parts[11], "reference_omega_z_dps"),
        )
    if tag in _REPLY_KINDS:
        return Reply(tag, tuple(parts[1:]))
    return None
