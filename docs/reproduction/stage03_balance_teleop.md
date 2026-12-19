# stage03_balance_teleop 复现

## 1. 目标

验证直立环 PD、速度环 PI、转向环差模三环串级控制, MPU6050 姿态反馈, 起控/停机状态机, 串口 `s`/`c` 后备通道与 micro-ROS 无线遥控。

## 2. 前置条件

- 机械中值已通过人工测量或后续 `c` 命令标定; 车体电池电量充足。
- `config.h` 中 `UPRIGHT_*`、`SPEED_*`、`TURN_*`、`CMD_MAX_*`、`IMU_*` 与 `BALANCE_*` 参数已按实际装配设置。
- 车体周围留有足够空间, 操作者手扶车体; 初次联调前按 [tuning.md](tuning.md) 完成直立环、速度环与转向环整定。
- 网络与 Agent 按 [stage02_ros_motion.md](stage02_ros_motion.md) 第 3 节准备。

## 3. 构建与烧录

```bash
pio run -e stage03_balance_teleop
pio run -e stage03_balance_teleop -t upload
pio device monitor -e stage03_balance_teleop -b 115200
```

启动 Agent (独立终端):

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/YuXiangROS/Chap9/Robot_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

## 4. 联调步骤与命令行

```bash
# 1. 确认节点与话题 (节点应为 /fishbot_balance)
ros2 node list
ros2 topic info /cmd_vel -v
ros2 topic info /balance_enable -v

# 2. 停止状态下标定机械中值 (串口监视器发送 c)
#    终端输入 c 后等待 BALANCE_PRINT_MS 周期打印 [CALIB] zero_pitch=... deg

# 3. 武装请求 (或串口发送 s)
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"

# 4. 确认状态进入 RUN 后发布零速指令
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"

# 5. 低速直线运动
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}" -r 10

# 6. 原地转向
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.3}}" -r 10

# 7. 键盘遥控 (可选)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 8. 解除武装
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: false}"
```

## 5. 验收判据

1. 未武装时串口状态为 `state=IDLE`, `pwm_L`/`pwm_R` 为 0; 发送 `true` 且倾角满足 `UPRIGHT_ARM_ANGLE_DEG` 后进入 `state=RUN`。
2. 串口周期打印包含 `state`、`theta`、`omega`、`speed`、`target`、`omega_z`、`delta`、`pwm_L`、`pwm_R`。
3. 零速指令时车体保持直立; `linear.x > 0` 时速度反馈跟随目标并在 `SPEED_OUTPUT_LIMIT` 内稳定; `angular.z` 正负分别对应左转与右转。
4. 倾斜超过 `UPRIGHT_FALL_ANGLE_DEG` 时自动回到 `IDLE` 且 PWM 清零; Agent 断开后同样自动解除武装。
5. 串口 `c` 在 `IDLE` 下执行标定并输出新的 `[CALIB] zero_pitch`; 串口 `s` 与 `/balance_enable` 翻转等效。

## 6. 停止条件与排障

- 出现高频振荡、持续向一侧加速或车体倾倒风险时立即发送 `{data: false}` 或在串口发送 `s`, 必要时断开电机电源。
- 参数整定流程见 [tuning.md](tuning.md); 故障记录见 [troubleshooting.md](../troubleshooting.md) 第 4 节。
- 模型与算法见 [design/02_upright.md](../design/02_upright.md)、[design/03_speed.md](../design/03_speed.md)、[design/04_turn.md](../design/04_turn.md)。

## 7. 产物

三环串级直立控制固件、通过无线话题遥控与 `s`/`c` 后备操作的验收记录, 以及各环整定参数配置。
