# stage02_ros_motion 复现

## 1. 目标

验证 micro-ROS over WiFi 会话、`/cmd_vel` 订阅、运动学逆解与轮速 PID 控制, 以及 `/odom` 定时发布。

## 2. 前置条件

- 完成 [stage01_motion_bringup.md](stage01_motion_bringup.md) 的硬件与编码器方向验证。
- `config.h` 已设置 `WIFI_ROLE_AP`、对应分支的 WiFi/AP 凭据与 `AGENT_IP_STR`、`AGENT_PORT`。
- 上位机网络按 [tools/network.md](../tools/network.md) 配置完成并能 ping 通 ESP32。
- 车体架空或处于可安全运动区域。

## 3. 构建与烧录

```bash
pio run -e stage02_ros_motion
pio run -e stage02_ros_motion -t upload
pio device monitor -e stage02_ros_motion -b 115200
```

启动 Agent (独立终端):

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/YuXiangROS/Chap9/Robot_ws/install/setup.bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

## 4. 联调步骤与命令行

```bash
# 1. 确认固件节点在线
ros2 node list
# 期望出现 /fishbot_motion_control

# 2. 确认订阅与发布端点
ros2 topic info /cmd_vel -v
ros2 topic info /odom -v

# 3. 发布零速指令确认话题链路
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"

# 4. 发布低速直线指令 (持续 10 Hz)
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}" -r 10

# 5. 读取里程计
ros2 topic echo /odom

# 6. 读取里程计频率
ros2 topic hz /odom
```

## 5. 验收判据

1. 串口输出包含 `[micro_ros] node "fishbot_motion_control" ready, spinning`, 且 Agent 端出现会话建立日志。
2. `ros2 topic info /cmd_vel -v` 中固件端为订阅者; `ros2 topic info /odom -v` 中固件端为发布者。
3. 发布 `linear.x = 0.05` 时两轮按 `WHEEL_DISTANCE_MM` 与 `DISTANCE_PER_TICK_MM` 标定值转动; 发布 `angular.z = 0.2` 时左右轮反向差速。
4. `/odom` 持续输出, `twist.linear.x` 随车速变化, 频率接近 `1000 / ODOM_PUBLISH_MS`。
5. 发布全零 `/cmd_vel` 后轮速收敛到 0。

## 6. 停止条件与排障

- 现象: 串口无节点日志 -> 核对 `AGENT_IP_STR` 与本机 IP、UDP 8888 防火墙、`WIFI_ROLE_AP` 分支。
- 现象: 有节点但 `/cmd_vel` 无订阅 -> 检查 `CMD_VEL_TOPIC` 与实际发布话题名。
- 现象: 电机方向与指令相反 -> 调整 `config.h` 中引脚映射或目标符号约定, 不在调用点临时取负。
- 停止条件: 连续出现轮速发散或车体倾覆风险时立即断开电机供电。

## 7. 产物

可建立的 micro-ROS 会话、`/cmd_vel` 控制与 `/odom` 里程计输出证据; 网络配置文档与 Agent 启动命令。
