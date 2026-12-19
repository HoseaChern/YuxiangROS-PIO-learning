# stage01_motion_bringup 复现

## 1. 目标

验证电机驱动、编码器采样、速度换算、PID 轮速闭环与运动学逆解的综合链路, 不依赖 ROS 2 与上位机。

## 2. 前置条件

- 完成 [index.md](index.md) 第 2 节的硬件接线与 `config.h` 复制。
- 确认 `config.h` 中 `MOTOR_*_PIN_*`、`ENC_*_PIN_*`、`WHEEL_DISTANCE_MM`、`DISTANCE_PER_TICK_MM`、`PID_KP/KI/KD`、`PID_OUTPUT_LIMIT`、`TARGET_LINEAR_SPEED_MM_S`、`TARGET_ANGULAR_SPEED_RAD_S` 与硬件一致。
- 将车体架空使两轮离地, 或准备足够空间并确保可随时断开电机供电。

## 3. 构建与烧录

```bash
cp include/RobotConfig/config.example.h include/RobotConfig/config.h
pio run -e stage01_motion_bringup
pio run -e stage01_motion_bringup -t upload
pio device monitor -e stage01_motion_bringup -b 115200
```

## 4. 运行与验收

固件在 `setup()` 中初始化编码器、电机、PID 控制器与运动学参数, 用 `TARGET_LINEAR_SPEED_MM_S` 和 `TARGET_ANGULAR_SPEED_RAD_S` 执行一次运动学逆解, 将得到的目标轮速作为左右 PID 目标。`loop()` 每 `LOOP_DELAY_MS` 调用一次控制更新并通过串口打印里程计 `x`、`y`、`yaw`。

验收步骤:

1. 上位机观察串口持续输出 `x = ... y = ... yaw = ...`。
2. 架空状态下两轮应按逆解目标速度转动且方向正确; 若左右方向相反, 核对 `MOTOR_*_PIN_A/B` 接线。
3. 手拨一轮观察编码器读数方向应与轮子前进方向一致; 若方向错误, 检查 `ENC_*_PIN_A/B` 接线。
4. 停止监视器并断开电机电源, 记录串口里程计变化与目标符号是否一致。

## 5. 产物与停止条件

- 产物: 通过编译并烧录的 `stage01_motion_bringup` 固件; 串口里程计输出证据。
- 若电机不转: 检查 `MOTOR_*_PIN_*` 与供电; 若里程计不变: 检查 `ENC_*_PIN_*` 与 `DISTANCE_PER_TICK_MM`; 若轮速发散: 降低 `PID_OUTPUT_LIMIT` 或复核 `PID_*` 极性后重新构建。

## 6. 关联文档

控制环模型见 [design/02_upright.md](../design/02_upright.md) 与 [design/03_speed.md](../design/03_speed.md), 运动学接口见 [lib/Kinematics/README.md](../../lib/Kinematics/README.md), 参数整定见 [tuning.md](tuning.md)。
