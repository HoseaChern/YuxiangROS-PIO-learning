# FishBotCtrl_ESP32

> Companion firmware for Chapter 9 of *ROS 2 Robot Development: From Basics to
> Practice* (ISBN not listed here; see `docs/references.md`). The main firmware
> runs on ESP32-S3 with PlatformIO and Arduino framework: two-wheel self-balancing
> control over micro-ROS plus laser lidar TCP passthrough.

[中文版](./README.md)

## Repository Map

```text
include/                    shared headers
  RobotConfig/              local primary config.h (ignored) and synchronized mirror config.example.h
  NetBoot/                  STA/AP network boot and micro-ROS transport setup
  SemanticEnums/            semantic enums
lib/                        local algorithm libraries and vendored third-party libraries
src/fishbot_ctrl/           main firmware: stage03 base + stage04 lidar + stage02 odometry
src/examples/               book code snippets, contents unchanged
src/tools/                  motor direction self-test (tool01_motor_check) and encoder calibration (tool02_encoder_calibration)
src/stages/                 progressive stage firmwares, final source per stage
  stage01_motion_bringup    inverse kinematics + PID wheel speed loop
  stage02_ros_motion        micro-ROS /cmd_vel subscription and /odom publication
  stage03_balance_teleop    cascaded upright control + wireless teleoperation
  stage04_lidar_bridge      lidar UART to TCP passthrough (independent branch)
test/                       pio test unit test directory
tuning/                     wired USB serial online tuning host for the main firmware (optional tune build)
docs/                       design, reproduction, tuning, troubleshooting, references
platformio.ini              main firmware, 4 examples and 4 stage environments
```

## Main Firmware Fusion

The main firmware uses `stage03_balance_teleop` as its baseline for the three-loop
balance controller, `/cmd_vel` and `/balance_enable` subscriptions, and serial
`s`/`c` commands. It adds the `bridge_task` from `stage04_lidar_bridge` for lidar
UART1 to TCP passthrough and motor PWM, sharing the WiFi connection established by
`micro_ros_task`. It also adds the `/odom` publisher from `stage02_ros_motion` to
the same micro-ROS executor. See [docs/design/index.md](docs/design/index.md).

## Quick Self-Check

```bash
# existing setup: edit include/RobotConfig/config.h directly
# new machine only:
cp include/RobotConfig/config.example.h include/RobotConfig/config.h
pio run -e esp32-s3-devkitc-1
pio test -d test -e native
```

`config.h` is the primary compile and upload configuration. `config.example.h` is its
repository mirror: keep shared constants and structure synchronized from `config.h` to
`config.example.h`, while machine-specific pin, WiFi and calibration values stay local.
See [docs/reproduction/index.md](docs/reproduction/index.md) for full build, upload and
integration commands.

## Documentation Index

- [docs/index.md](docs/index.md): reading path and document conventions
- [docs/design/index.md](docs/design/index.md): architecture and design topic links
- [docs/reproduction/index.md](docs/reproduction/index.md): setup, build, integration, navigation
- [docs/reproduction/tuning.md](docs/reproduction/tuning.md): controller tuning procedure
- [docs/reproduction/motor_encoder_tools.md](docs/reproduction/motor_encoder_tools.md): motor direction self-test and encoder pulse calibration tools
- [docs/design/08_auto_tuning.md](docs/design/08_auto_tuning.md): wired USB serial online tuning protocol, safety, cost and search; usage in [tuning/README.md](tuning/README.md)
- [docs/troubleshooting.md](docs/troubleshooting.md): build, network, lidar and control faults
- [docs/tools/](docs/tools/): PlatformIO usage and network configuration
- [docs/references.md](docs/references.md): book and library references

## License

See [LICENSE](LICENSE).
