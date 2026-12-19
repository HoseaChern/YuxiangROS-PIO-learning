# 主固件建图与导航联调

## 1. 整机联调任务与起控契约

整机联调是最终形态。分工原则：硬件操作（上电、按 RST、遥控走位）由人工完成；
软件改动、编译验证与流程指导按本节执行。流程沿用原书 9.5.2~9.5.4 的路径框架：
**TF 构建（9-55~9-61）→ 上下位互通验证 → 一键 bringup 联调（9-62）→ 建图
（9-63）→ 存图（9-64）→ 导航（9-65/9-66）**，各代码清单与本工程的对应见 2。
除特别注明外，所有命令均在上位机新终端执行，每个常驻进程独占一个终端，
机器人保持上电。两侧仓库与执行位置：

- 上位机（ROS 2 侧）：远程仓库 `YuXiangROS-jazzy-learning`，本地工作空间
  `~/Documents/ROS/YuXiangROS/Chap9/Robot_ws`（下称 Robot_ws），3~7 的
  ros2 / colcon 命令均在此执行（新终端先 `source install/setup.bash`）；
- 下位机（ESP32-S3 固件侧）：远程仓库 `FishBotCtrl_ESP32`（本仓库），
  仅 3 前置的固件烧录涉及。

**起控契约**：融合固件即主固件 `src/fishbot_ctrl/main.cpp`，其本身是两轮自平衡控制固件：直立环
PD 直接输出 PWM，`/cmd_vel` 只作为速度环外环的目标速度。未武装时状态机停在 IDLE
且不输出任何 PWM，故一切依赖运动的联调（T1、建图遥控、导航）都必须先武装：

```bash
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"
```

武装后倾角进入机械中值窗口（`UPRIGHT_ARM_ANGLE_DEG`）即进入 RUN；以下三种情况
立即停机：`/balance_enable` 置 false、倾角超出 `UPRIGHT_FALL_ANGLE_DEG`、micro-ROS
会话断开（Agent 关闭或断网）。

## 2. 原书代码清单与本工程对应

| 原书清单 | 内容                   | 本工程对应                                                   |
| -------- | ---------------------- | ------------------------------------------------------------ |
| 9-55     | fishbot.urdf           | robot_description/urdf/fishbot.urdf，TF 静态链来源           |
| 9-57     | urdf2tf.launch.py      | robot_description/launch/urdf2tf.launch.py                   |
| 9-59     | 启动 urdf2tf           | 见 3 步骤 1                                                  |
| 9-60     | odom2tf.cpp            | robot_bringup/src/odom2tf.cpp，可执行名 odom2tf              |
| 9-62     | bringup.launch.py      | robot_bringup/launch/bringup.launch.py，ydlidar 延时 5s 启动 |
| 9-63     | slam_toolbox 在线建图  | 见 5, 默认帧参数与本工程 TF 链一致                           |
| 9-64     | map_saver_cli 保存地图 | 见 6, 保存后拷入 maps/ 并重新编译                            |
| 9-65     | 复制 nav2 参数模板     | config/nav2_params.yaml 已存在，参数修改见 7                 |
| 9-66     | 启动导航               | 包名为 robot_navigation2，见 7                               |

## 3. 分步联调：构建 TF 链与上下位互通（原书 9-55~9-61 路径）

分步目的：逐段验证 TF 与话题，出问题时能定位到段。前置（下位机侧，本仓库）：
烧录融合固件 `pio run -e esp32-s3-devkitc-1 -t upload`；其余步骤均在上位机。
上位机与 ESP32 同网段。

融合固件的串口同时输出两类日志：透传链路的 `[MOTOR]`（setup 打印一次）、`[UART]`
（每 2s 一次，第 0 步无条件计数，末尾附 `TCP 未连/已连`）、`[TCP]`（连接状态变化时），
以及控制链路的 `state=... theta=... pwm_L=... pwm_R=...`（10Hz），据此可在同一串口区分
雷达链路与平衡控制的状态。注意 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1 的 pty 从端读者约束在整机联调阶段同样成立：`bringup` 里
ydlidar 由 TimerAction 延时 5s 启动，在此之前 tcp_server 会反复断开 ESP32，`[UART]` 行末
显示 `TCP 未连` 且数字仍应为数千，属正常现象。

### 步骤 1（终端 1）：启动 urdf2tf（原书 9-59）

```bash
ros2 launch robot_description urdf2tf.launch.py
```

验证：`ros2 run tf2_tools view_frames` 生成 frames.pdf，应出现
base_footprint → base_link → laser_link 静态链。

### 步骤 2（终端 2）：启动 micro_ros_agent，随后给机器人上电

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

验证：agent 打印上下位机连接成功；另开终端 `ros2 topic hz /odom` 约 20Hz
（融合固件发布，TF：odom → base_footprint；里程计发布与是否武装无关）。

### 步骤 3（终端 3）：启动 odom2tf 节点（原书 9-60 的可执行）

```bash
ros2 run robot_bringup odom2tf
```

### 步骤 4（终端 4）：rqt_tf_tree 验证完整 TF 链

```bash
ros2 run rqt_tf_tree rqt_tf_tree
```

预期一条完整链：odom → base_footprint → base_link → laser_link
（前段来自 odom2tf，后段来自 urdf2tf）。

## 4. 一键联调（原书 9-62）与整机实测 T1~T3（上位机）

分步验证通过后，改用 bringup 一键入口（agent + urdf2tf + odom2tf +
tcp_server + ydlidar 串起；因雷达驱动依赖串口转 WiFi 驱动，且 ydlidar 打开从端前
tcp_server 无法保持与 ESP32 的连接（[06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1），ydlidar 用 TimerAction 延时 5s 启动，
用于覆盖 tcp_server 建 pty 与 ESP32 的一次重连，与分步等价）。该入口内 tcp_server 的 `serial_port`
以节点 `parameters` 形式传入，不存在 [stage04_lidar_bridge.md](stage04_lidar_bridge.md) 2.2 节所述的裸参数问题。先重新构建再运行：

```bash
colcon build --packages-select robot_bringup
ros2 launch robot_bringup bringup.launch.py
```

随后给机器人重新上电，在各节点正常运行后检查各话题和 TF 结构
（原书 9-62 段落）。运动检查前先武装（见本节起控契约）：

```bash
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"
```

检查项：

| 步骤    | 操作                            | 判定                                                               |
| ------- | ------------------------------- | ------------------------------------------------------------------ |
| T1 运动 | 武装后 pub /cmd_vel             | 底盘响应；`ros2 topic hz /odom` 约 20Hz                            |
| T2 雷达 | bringup 已含 tcp_server+ydlidar | `ros2 topic hz /scan` 不低于 13 Hz（hz 自带 sensor QoS，不加参数） |
| T3 压测 | T1+T2 同时运行 5 分钟以上       | 频率稳定；无 TCP 重连风暴；`/odom` 连续无中断                      |

## 5. 建图（原书 9-63）（上位机）

终端安排：终端 1 保持 bringup 运行，终端 2 启动 slam_toolbox，终端 3 遥控：

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=False
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

说明：slam_toolbox 默认 base_frame=base_footprint、odom_frame=odom、
scan_topic=/scan，与本工程 TF 链一致，无需自定义配置；遥控慢速走遍场地，
slam_toolbox 只消费数据不产生运动。可选另开终端 rviz2（Fixed Frame 设 map、
添加 /map 显示）观察建图质量。

遥控前机器人必须处于武装状态（见本节起控契约），否则 `/cmd_vel` 不产生任何运动。
若建图途中倒地停机，里程计不会被清零（固件在停止状态下仍逐周期积分，只是轮速为 0），
重新武装后位姿从原值续算；倒地过程中车轮空转产生的位姿误差无法被里程计观测，
会逐渐累积到地图上，故倒地后建议重新建图。

## 6. 保存地图并入库（原书 9-64）（上位机）

建图满意后，在任意终端（工作目录即保存位置）执行：

```bash
ros2 run nav2_map_server map_saver_cli -f room
cp room.pgm room.yaml <Robot_ws>/src/robot_navigation2/maps/
colcon build --packages-select robot_navigation2
```

注意：`navigation2.launch.py` 默认从 install 空间的 `maps/room.yaml`
加载地图，不拷贝、不重编译则 map_server 加载失败。

## 7. 导航（原书 9-65 / 9-66）（上位机）

前置：关闭 slam_toolbox——建图与定位都发布 map→odom TF，并存会冲突。

修改 `config/nav2_params.yaml`（原书 9-65 模板的既有拷贝）：

- MPPI FollowPath `vx_max`: 0.5 → 0.25；velocity_smoother `max_velocity`:
  [0.5, 0.0, 2.0] → [0.25, 0.0, 1.6]（底盘实际极速约 0.2~0.3 m/s）；
- `inflation_radius`: 0.7 → 0.35（local_costmap 与 global_costmap 两处）。

启动（原书 9-66，包名为 robot_navigation2，终端 1 保持 bringup）：

```bash
ros2 launch robot_navigation2 navigation2.launch.py use_sim_time:=False
```

随后 rviz2 用 2D Pose Estimate 给 AMCL 初始位姿（不给则定位发散），再用
Nav2 Goal 下发目标点，观察路径跟踪与避障。

Nav2 通过 `/cmd_vel` 驱动机器人，故整个导航过程必须保持武装（见本节起控契约）；
中途因倒地或 Agent 断开停机时，重新武装并重给初始位姿后再下发目标点。

## 8. 执行顺序总览

```text
3 分步联调 → 4 一键联调+T1~T3 → 5 建图 → 6 存图入库 → 7 导航
```
