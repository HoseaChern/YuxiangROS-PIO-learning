# 主固件融合复现

## 1. 目标

在单块 ESP32-S3 上运行主固件 `src/fishbot_ctrl/main.cpp`, 同时完成:

1. 以 `stage03_balance_teleop` 为基线的三环串级平衡控制与无线遥控;
2. 融合 `stage02_ros_motion` 的 `/odom` 里程计发布;
3. 融合 `stage04_lidar_bridge` 的雷达 UART 到 TCP 透传与雷达电机 PWM 驱动。

架构、任务划分与并发设计见 [design/07_fusion.md](../design/07_fusion.md), 指令接口见 [design/05_teleop.md](../design/05_teleop.md)。

## 2. 前置条件

- [stage03_balance_teleop.md](stage03_balance_teleop.md) 的三环控制验收通过, 且参数已写入 `config.h`。
- [stage02_ros_motion.md](stage02_ros_motion.md) 的 micro-ROS 会话与 `/odom` 验收通过。
- `config.h` 已配置 `WIFI_*`、`AGENT_IP_STR`、`AGENT_PORT`、`BRIDGE_TCP_PORT`、`LIDAR_*` 与 `BRIDGE_*`。
- 雷达 5V 独立供电 (≥1A) 并共地; 上位机网络按 [tools/network.md](../tools/network.md) 配置完成。
- 车体周围留有安全空间; 首次运行前将车体架空或由操作者扶住。

## 3. 构建与烧录

```bash
cp include/RobotConfig/config.example.h include/RobotConfig/config.h
# 按本地部署修改 config.h
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
pio device monitor -e esp32-s3-devkitc-1 -b 115200
```

上位机准备 (独立终端):

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/YuXiangROS/Chap9/Robot_ws/install/setup.bash
```

## 4. 分步运行命令

### 4.1 启动 micro-ROS Agent

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

固件串口应出现 `[micro_ros] node "fishbot_balance" ready, spinning`。若 Agent 后启动, 固件自动重试并建立会话, 无需复位。

### 4.2 验证话题与里程计

```bash
ros2 node list
# 期望 /fishbot_balance

ros2 topic info /cmd_vel -v
ros2 topic info /balance_enable -v
ros2 topic info /odom -v

ros2 topic hz /odom
# 期望频率约 1000 / ODOM_PUBLISH_MS Hz

ros2 topic echo /odom --once
```

### 4.3 起控与机械中值标定

停止状态下在串口监视器输入 `c` 执行机械中值标定, 等待日志 `[CALIB] zero_pitch=... deg`。然后武装:

```bash
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"
```

串口发送 `s` 与翻转 `/balance_enable` 等效。武装后且倾角进入 `UPRIGHT_ARM_ANGLE_DEG` 窗口, 串口日志进入 `state=RUN` 并输出 PWM。

### 4.4 速度与转向指令

```bash
# 零速保持直立
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}" -r 10

# 低速前进
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}" -r 10

# 原地左转 (正 angular.z)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.3}}" -r 10

# 键盘遥控
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### 4.5 雷达透传联调

启动上位机 TCP server:

```bash
ros2 run ros_serial2wifi tcp_server \
  --ros-args -p serial_port:=/tmp/tty_laser -p tcp_port:=8889
```

启动雷达驱动 (独立终端, 须在 tcp_server 之后):

```bash
ros2 launch ydlidar ydlidar_launch.py
ros2 topic hz /scan
ros2 topic echo /scan --once --qos-reliability best_effort
```

串口下位机日志应出现 `[UART] 最近 2s 收到 ... 字节 (TCP 已连)` 与 `[TCP] 已连接`。详细雷达判定依据见 [design/06_lidar_bridge.md](../design/06_lidar_bridge.md), 独立验证流程见 [stage04_lidar_bridge.md](stage04_lidar_bridge.md)。

### 4.6 停机

```bash
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: false}"
```

或在串口发送 `s`。停机后 `pwm_L`、`pwm_R` 输出为 0, 状态回到 `state=IDLE`。停止雷达与上位机进程的逆序操作见 [stage04_lidar_bridge.md](stage04_lidar_bridge.md) 第 3 节。

## 5. 验收判据

1. 构建与烧录成功, 串口打印 MPU6050 校准与任务启动日志。
2. `/fishbot_balance` 节点在线; `/cmd_vel`、`/balance_enable` 存在固件订阅; `/odom` 持续发布且频率符合 `ODOM_PUBLISH_MS`。
3. 仅武装并满足起控窗口后输出 PWM; `/balance_enable` false、倾角超限或 Agent 断开后自动停机。
4. `/cmd_vel` 线速度与角速度指令驱动车体运动, `/odom` 位姿与速度反馈随运动变化。
5. 雷达链路 `[UART]` 计数稳定、`[TCP] 已连接`、上位机 `/scan` 持续出数。
6. 串口状态打印包含状态机、角度、角速度、速度、目标、差模与左右 PWM 字段。

## 6. 停止条件与排障

- 出现失控风险时立即发送 `/balance_enable false` 或在串口发送 `s`, 必要时断开电机电源。
- 无法建立节点: 检查网络与 Agent 地址; 无法发布 `/odom`: 检查 `ODOM_PUBLISH_MS` 与 `EXECUTOR_HANDLES` 配置; 雷达无数据: 按 [stage04_lidar_bridge.md](stage04_lidar_bridge.md) 逐级检查供电、雷达电机 PWM、串口与 TCP。
- 故障现象与控制参数处理见 [troubleshooting.md](../troubleshooting.md); 参数整定见 [tuning.md](tuning.md)。

## 7. 产物

可独立运行的主固件与完整运行记录: micro-ROS 节点日志、话题验证输出、`/odom` 数据、雷达 `/scan` 数据与会话/停机验收结果。
