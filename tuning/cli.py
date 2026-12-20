"""命令行入口: 端口扫描、握手、遥测监视与在线整定."""

from __future__ import annotations

import argparse
import json
import sys
import time
from dataclasses import replace
from pathlib import Path
from typing import Any

from tuning.link import DeviceError, SerialTransport, TuneLink
from tuning.optimizer import FallDuringTuning, search_phase
from tuning.profile import load_profile
from tuning.report import format_config_patch
from tuning.session import RobotSession
from tuning.trials import TrialAborted, TrialOutcome, TrialRunner

DEFAULT_PROFILE = (
    Path(__file__).resolve().parents[1] / "configs" / "tuning" / "balance_online.toml"
)


def _open_session(args: argparse.Namespace) -> tuple[RobotSession, TuneLink]:
    transport = SerialTransport(args.port, baudrate=args.baud)
    link = TuneLink(transport, request_timeout=args.timeout)
    return RobotSession(link), link


def _cmd_ports(_: argparse.Namespace) -> int:
    from serial.tools import list_ports

    ports = sorted(list_ports.comports(), key=lambda item: item.device)
    if not ports:
        print("未发现串口设备")
        return 1
    for item in ports:
        print(f"{item.device}\t{item.description}")
    return 0


def _cmd_info(args: argparse.Namespace) -> int:
    session, link = _open_session(args)
    try:
        names = session.info()
        print(f"protocol=1, parameters={len(names)}")
        for name in names:
            print(f"{name} = {session.get(name):.8g}")
        return 0
    finally:
        link.close()


def _cmd_monitor(args: argparse.Namespace) -> int:
    session, link = _open_session(args)
    try:
        session.start_stream(args.divider)
        print(
            "timestamp_ms,state,theta_deg,omega_pitch_dps,omega_z_dps,"
            "speed_mm_s,pwm_left,pwm_right,ref_speed_mm_s,ref_omega_z_dps"
        )
        deadline = time.monotonic() + args.seconds
        next_heartbeat = 0.0
        try:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_heartbeat:
                    session.heartbeat()
                    next_heartbeat = now + 0.1
                sample = session.next_telemetry(min(0.2, deadline - now))
                if sample is None:
                    continue
                print(
                    f"{sample.timestamp_ms},{sample.state},{sample.theta_deg:.2f},"
                    f"{sample.omega_pitch_dps:.2f},{sample.omega_z_dps:.2f},"
                    f"{sample.speed_mm_s:.2f},{sample.pwm_left},{sample.pwm_right},"
                    f"{sample.reference_speed_mm_s:.1f},"
                    f"{sample.reference_omega_z_dps:.1f}"
                )
        finally:
            try:
                session.stop()
            except Exception:
                pass
        return 0
    finally:
        link.close()


def _cmd_tune(args: argparse.Namespace) -> int:
    profile = load_profile(args.profile)
    if args.max_rounds is not None:
        if not 1 <= args.max_rounds <= 10:
            raise ValueError("--max-rounds must lie in [1, 10]")
        profile = replace(
            profile, search=replace(profile.search, max_rounds=args.max_rounds)
        )

    session, link = _open_session(args)
    run_dir = (
        Path(args.out)
        if args.out
        else Path("tuning_runs") / time.strftime("%Y%m%d_%H%M%S")
    )
    baseline: dict[str, float] = {}
    state: dict[str, float] = {}
    final_applied: dict[str, float] | None = None
    failure: str | None = None
    completed_phases: list[dict[str, Any]] = []
    trials_file = None

    try:
        names = session.info()
        if not names:
            raise RuntimeError("firmware exposes no tunable parameters")
        baseline = session.read_gains(names)
        state = dict(baseline)
        missing = {name for phase in profile.phases for name in phase.params} - set(
            baseline
        )
        if missing:
            raise ValueError(
                f"profile references unknown firmware params: {sorted(missing)}"
            )

        print(f"设备参数: {', '.join(names)}")
        for phase in profile.phases:
            for name in phase.params:
                value = baseline[name]
                low, high = phase.bounds[name]
                print(f"  {phase.name}.{name}: base={value:.6g} bounds=[{low}, {high}]")
        print(
            f"安全阈值: tilt_abort={profile.tilt_abort_deg} deg, "
            f"heartbeat={profile.heartbeat_ms} ms, "
            f"telemetry_divider={profile.telemetry_divider}"
        )
        if not args.execute:
            print("当前为预演模式: 仅读取设备参数与检查配置, 未写参、未武装。")
            print("确认小车已可靠支撑或手扶、周围净空后, 加 --execute 执行真实试次。")
            return 0

        run_dir.mkdir(parents=True, exist_ok=True)
        trials_path = run_dir / "trials.jsonl"
        trials_file = trials_path.open("w", encoding="utf-8")
        runner = TrialRunner(
            session,
            profile.weights,
            telemetry_divider=profile.telemetry_divider,
            heartbeat_ms=profile.heartbeat_ms,
            arm_timeout_s=profile.arm_timeout_s,
            tilt_abort_deg=profile.tilt_abort_deg,
        )
        current_phase = profile.phases[0]
        trial_counter = 0

        def evaluate(gains: dict[str, float], label: str) -> TrialOutcome:
            return runner.run(gains, current_phase.scenario)

        def on_trial(
            phase_name: str,
            label: str,
            gains: dict[str, float],
            outcome: TrialOutcome,
        ) -> None:
            nonlocal trial_counter
            trial_counter += 1
            payload = {
                "trial": trial_counter,
                "phase": phase_name,
                "label": label,
                **outcome.to_dict(),
            }
            assert trials_file is not None
            trials_file.write(json.dumps(payload, ensure_ascii=False) + "\n")
            trials_file.flush()
            metrics = outcome.metrics
            print(
                f"[{trial_counter:03d}] {phase_name}/{label} "
                f"score={metrics.score:.6g} fallen={metrics.fallen} "
                f"theta_rms={metrics.theta_rms_deg:.2f} "
                f"speed_rms={metrics.speed_error_rms_mm_s:.1f} "
                f"yaw_rms={metrics.yaw_error_rms_dps:.1f} reason={outcome.reason}"
            )

        success = False
        try:
            for phase in profile.phases:
                current_phase = phase
                print(f"== 阶段 {phase.name}: {', '.join(phase.params)} ==")
                result = search_phase(phase, state, profile.search, evaluate, on_trial)
                for name in phase.params:
                    state[name] = result.gains[name]
                completed_phases.append(
                    {
                        "phase": phase.name,
                        "trials": result.trials,
                        "score": result.score,
                        "gains": result.gains,
                    }
                )
                print(
                    f"-- {phase.name} 完成: trials={result.trials}, "
                    f"score={result.score:.6g}, gains={result.gains}"
                )

            final_gains = dict(baseline) if args.restore_baseline else dict(state)
            session.stop()
            session.apply_gains(final_gains)
            session.stop()
            final_applied = final_gains
            success = True
            patch = format_config_patch(final_applied)
            summary = {
                "baseline": baseline,
                "best": state,
                "applied": final_applied,
                "phases": completed_phases,
                "error": None,
                "cpp_patch": patch,
            }
            (run_dir / "summary.json").write_text(
                json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
            )
            print("\n整定完成, 本次已写入设备的参数:")
            for name, value in final_applied.items():
                print(f"  {name} = {value:.8g}")
            print("\n写入 config.h 的参考片段:")
            print(patch)
            print(f"\n全部试次与遥测样本: {trials_path}")
            print(f"摘要: {run_dir / 'summary.json'}")
            return 0
        except FallDuringTuning as exc:
            failure = str(exc)
            print(f"试次失败, 停止整定并恢复基线: {failure}", file=sys.stderr)
            return 2
        except (TrialAborted, DeviceError, TimeoutError) as exc:
            failure = str(exc)
            print(f"整定中止: {failure}", file=sys.stderr)
            return 1
        except KeyboardInterrupt:
            failure = "interrupted by user"
            print("\n用户中断, 停止并恢复基线", file=sys.stderr)
            return 130
        finally:
            try:
                session.stop()
            except Exception:
                pass
            if not success:
                if failure is None:
                    failure = "unexpected abort"
                try:
                    session.apply_gains(baseline)
                    session.stop()
                    print("已恢复基线参数并解除武装")
                except Exception as restore_error:
                    print(f"恢复基线失败: {restore_error}", file=sys.stderr)
            if trials_file is not None:
                trials_file.close()
            if not success:
                summary = {
                    "baseline": baseline,
                    "best": state,
                    "applied": None,
                    "phases": completed_phases,
                    "error": failure,
                }
                try:
                    (run_dir / "summary.json").write_text(
                        json.dumps(summary, ensure_ascii=False, indent=2),
                        encoding="utf-8",
                    )
                except OSError:
                    pass
    finally:
        link.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="python -m tuning")
    subparsers = parser.add_subparsers(dest="command", required=True)

    ports = subparsers.add_parser("ports", help="列出可用串口")
    ports.set_defaults(func=_cmd_ports)

    def add_serial_options(subparser: argparse.ArgumentParser) -> None:
        subparser.add_argument(
            "--port", required=True, help="USB 串口设备, 如 /dev/ttyACM0"
        )
        subparser.add_argument(
            "--baud", type=int, default=115200, help="波特率, 默认 115200"
        )
        subparser.add_argument(
            "--timeout", type=float, default=1.0, help="请求超时, 单位 s"
        )

    info = subparsers.add_parser("info", help="握手并读取固件可调参数")
    add_serial_options(info)
    info.set_defaults(func=_cmd_info)

    monitor = subparsers.add_parser("monitor", help="读取并打印遥测")
    add_serial_options(monitor)
    monitor.add_argument("--seconds", type=float, default=5.0)
    monitor.add_argument("--divider", type=int, default=2)
    monitor.set_defaults(func=_cmd_monitor)

    tune = subparsers.add_parser("tune", help="按配置执行在线整定")
    add_serial_options(tune)
    tune.add_argument("--profile", default=str(DEFAULT_PROFILE))
    tune.add_argument("--out", default=None, help="日志与结果目录")
    tune.add_argument("--execute", action="store_true", help="执行真实试次; 缺省仅预演")
    tune.add_argument("--max-rounds", type=int, default=None)
    tune.add_argument(
        "--restore-baseline",
        action="store_true",
        help="结束后恢复并写回基线参数 (默认保留最优参数直到断电)",
    )
    tune.set_defaults(func=_cmd_tune)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return int(args.func(args))
    except (DeviceError, TrialAborted, TimeoutError, ValueError, RuntimeError) as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1
