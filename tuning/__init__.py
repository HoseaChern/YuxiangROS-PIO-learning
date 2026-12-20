"""FishBot 主固件有线 USB 串口在线增益整定.

上位机只依赖 ``lib/AutoTuneSerial`` 定义的 ASCII 行协议, 不导入或复刻固件控制律;
设计说明见 ``docs/design/08_auto_tuning.md``, 使用说明见 ``tuning/README.md``.
"""

from tuning.metrics import CostWeights, TrialMetrics, evaluate_trial, sample_cost
from tuning.optimizer import FallDuringTuning, PhaseResult, search_phase
from tuning.profile import Scenario, TuningProfile, Waypoint, load_profile
from tuning.protocol import (
    PROTOCOL_VERSION,
    Reply,
    Telemetry,
    encode_command,
    parse_line,
)

__all__ = [
    "PROTOCOL_VERSION",
    "CostWeights",
    "FallDuringTuning",
    "PhaseResult",
    "Reply",
    "Scenario",
    "Telemetry",
    "TrialMetrics",
    "TuningProfile",
    "Waypoint",
    "encode_command",
    "evaluate_trial",
    "load_profile",
    "parse_line",
    "sample_cost",
    "search_phase",
]
