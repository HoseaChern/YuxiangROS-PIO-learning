# 融合固件：里程计发布与雷达透传

## 1. 架构设计

### 1.1 话题契约

| 话题    | 类型                | 方向 | 内容                                                         |
| ------- | ------------------- | ---- | ------------------------------------------------------------ |
| `/odom` | `nav_msgs/Odometry` | 发布 | 位姿与速度, `frame_id=odom`, `child_frame_id=base_footprint` |

指令话题 `/cmd_vel` 与 `/balance_enable` 的字段映射与限幅约定见 [05_teleop.md](05_teleop.md) 第 1 节, 主固件复用同一约定。

节点名 `fishbot_balance` 在主固件与 `stage03_balance_teleop` 本地定义; `stage02_ros_motion` 使用 `NODE_NAME` (`fishbot_motion_control`), 避免同一 Agent 下同名节点冲突。串口命令与 `/cmd_vel` 的分工见 [05_teleop.md](05_teleop.md) 第 3 节。

串口处理有两处取舍与阶段固件不同：

1. **每周期至多消费一个字符**：串口积压摊薄到多个控制周期处理，不在 5 ms 节拍内长时间读 UART；
2. **标定采样期间不响应新命令**：保证 $40 \times 5\ \mathrm{ms} = 0.2\ \mathrm{s}$ 的采样窗口不被 `s` 等命令打断，采样数据不被污染。

### 1.2 任务划分与并发

| 任务             | 核     | 优先级 | 节拍       | 职责                                     |
| ---------------- | ------ | ------ | ---------- | ---------------------------------------- |
| `balance_task`   | core1  | 5      | 5 ms       | 姿态读取、三环控制、里程计积分、串口命令 |
| `micro_ros_task` | 默认核 | 1      | 10 ms spin | executor、订阅回调、`/odom` 定时发布     |
| `bridge_task`    | core0  | 1      | 事件驱动   | UART1 ↔ TCP 透传                         |

分核依据：`balance_task` 钉 core1，避开 core0 上 WiFi 协议栈处理引起的调度抖动；`bridge_task` 钉 core0 与协议栈同核，TCP 读写不占用 core1 的控制节拍。`bridge_task` 只等待网络就绪，不调用 `WiFi.begin()`，避免重启协议栈打断 micro-ROS 的 UDP 会话。

跨核共享数据一律用 `portMUX_TYPE` 临界区保护，变量集与 `stage03_balance_teleop` 相同（`cmd_linear_mps`、`cmd_angular_rps`、`cmd_enable`）。主固件额外保护里程计对象 `kinematics`：该对象由 `balance_task` 逐周期积分、由 `odom_callback`（core0）拷贝读取，而一条 `/odom` 消息同时包含位姿与速度多个字段，不加锁会读到不同周期拼合的状态。

控制任务的延时用"补足到绝对时刻"而非 `vTaskDelayUntil`：后者在唤醒超时后把锚点重写为理论时刻并连续补跑控制周期，无线链路抖动时会放大输出突变；前者在超时后丢弃积压并重锚到当前时刻，只损失一拍相位。

### 1.3 起控与停机

适用固件: `stage03_balance_teleop` 与主固件共用同一状态机与安全阈值。

上电默认 `kIdle` 停止, 避免平放上电时因姿态接近中值而误起控。

起控条件: `/balance_enable` 为 true 且 $|\theta - \theta_0| \le \mathrm{UPRIGHT\_ARM\_ANGLE\_DEG} = 8^\circ$, 状态机由 `kIdle` 进入 `kRunning`, 三环同时清零积分, 避免残留误差造成起步冲击。

停机条件（任一满足即回到 `kIdle` 并清零 PWM，同时把 `cmd_enable` 置 false，避免上位机残留 true 时自动重新起控）：

1. `/balance_enable` 为 false；
2. $|\theta - \theta_0| \ge \mathrm{UPRIGHT\_FALL\_ANGLE\_DEG} = 45^\circ$ (倒地保护);
3. micro-ROS 会话断开 (`rclc_executor_spin_some` 返回非 `RCL_RET_OK`, Agent 关闭或断网)。

停机状态下里程计不停止积分：`control_step` 每周期都更新编码器速度与位姿，停机时轮速为 0，位姿保持在上一次值，重新武装后从该值续算。

## 2. 与阶段固件的收敛关系

| 来源                     | 收敛内容                                                                                     | 主固件的增量                                     |
| ------------------------ | -------------------------------------------------------------------------------------------- | ------------------------------------------------ |
| `stage03_balance_teleop` | 直立环 PD、速度环 PI、转向环差模、状态机、串口 `s`/`c`、micro-ROS 订阅、临界区、无线会话安全 | executor 句柄数 2 → 3 (新增发布者), 其余阈值不变 |
| `stage02_ros_motion`     | 里程计积分、`/odom` 发布、epoch 时间同步                                                     | 里程计对象加临界区                               |
| `stage04_lidar_bridge`   | UART1 配置、LEDC 驱动 M_CTR、TCP 双向透传                                                    | 透传任务绑定 core0，改为等待网络就绪             |

雷达透传方案见 [06_lidar_bridge.md](06_lidar_bridge.md), 独立验证见 [stage04_lidar_bridge.md](../reproduction/stage04_lidar_bridge.md), 主固件运行见 [main_firmware.md](../reproduction/main_firmware.md), 建图与导航联调见 [mapping_navigation.md](../reproduction/mapping_navigation.md)。

工程配置、初始化流程与上位机操作步骤见 [reproduction/main_firmware.md](../reproduction/main_firmware.md)。
