# RobotConfig 配置库

`include/RobotConfig` 是下位机固件共用的编译期配置入口, 集中保存与硬件接线、标定参数、网络部署相关的常量。固件源码只按参数名引用, 修改引脚、网络或 PID 参数时不需要改 `.cpp` 文件。

## 1. 配置模型与约束

配置分为四类:

1. 硬件映射: 电机 PWM、编码器输入、IMU I2C、雷达串口与调速引脚。
2. 标定参数: 直立环/速度环/转向环 PID 增益、运动学轮距与脉冲当量、机械中值、安全阈值。
3. 部署参数: WiFi 凭据、micro-ROS Agent IP/端口、STA/AP 拓扑与 SoftAP 参数。
4. 通用参数: 串口波特率、控制周期、任务栈、发布周期、话题与节点名。

约束:

- `config.h` 是实际编译烧录使用的本地主配置, 已被 `.gitignore` 忽略; `config.example.h` 是它的入库占位镜像, 只负责保存通用结构、缺省值与占位凭据。
- 主从关系: 新增或修改通用常量/配置结构时先改 `config.h`, 再把除本机专有值 (引脚、WiFi 凭据、标定增益等) 外的变更同步到 `config.example.h`; 两者共享的结构与通用常量必须保持一致。
- 两个文件使用同一 include guard `ROBOTCONFIG_H`, 同一翻译单元只能包含其中一个。
- `WIFI_SSID`/`WIFI_PASS` 要求可写 `char` 数组, 不能声明为 `constexpr`, 因为 `set_microros_wifi_transports` 接受 `char*`。
- 仅纳入跨固件共享、环境相关的常量; 固件行为逻辑与按环境变化的常量留在各固件本地定义。

## 2. 文件说明

| 文件 | 说明 |
| --- | --- |
| `config.h` | 本地主权配置, 实际编译使用, 不入库 |
| `config.example.h` | `config.h` 的入库占位镜像与同步模板, 含占位符凭据与默认参数 |
| `include/NetBoot/net_boot.h` | 网络自举函数, 按 `WIFI_ROLE_AP` 建网并注册 micro-ROS transport; 位于独立头文件目录 |
| `README.md` | 本库文档 |

## 3. 配置项分类

| 分组 | 常量 | 说明 |
| --- | --- | --- |
| 串口参数 | `SERIAL_BAUD` | 调试串口波特率 |
| 在线整定开关 | `FISHBOT_AUTO_TUNE` | `config.h` 与镜像默认 0; 调参环境 `esp32-s3-devkitc-1-tune` 注入 1 编译串口整定服务端 |
| 电机引脚 | `MOTOR_LEFT_PIN_A/B`, `MOTOR_RIGHT_PIN_A/B` | MCPWM 输出引脚 |
| 编码器引脚 | `ENC_LEFT_PIN_A/B`, `ENC_RIGHT_PIN_A/B` | PCNT 输入引脚 |
| 运动学参数 | `WHEEL_DISTANCE_MM`, `DISTANCE_PER_TICK_MM` | 轮距与单脉冲前进距离 |
| 阶段专用 | `STEP_DELAY_MS`, `MOTOR_SPEED`, `TARGET_SPEED_MM_S`, `TARGET_LINEAR_SPEED_MM_S`, `TARGET_ANGULAR_SPEED_RAD_S`, `PID_KP/KI/KD`, `PID_OUTPUT_LIMIT` | `stage01_motion_bringup` 的标定目标与轮速 PID 参数 |
| 单位换算 | `MPS_TO_MMPS`, `MS_TO_S`, `S_TO_NS` | 速度与时间戳换算 |
| 控制周期 | `LOOP_DELAY_MS` | 非任务式固件的主循环节拍 |
| 网络配置 | `AGENT_IP_STR`, `AGENT_PORT` | micro-ROS Agent 地址, 随 `WIFI_ROLE_AP` 取 STA/AP 两套值 |
| 网络拓扑 | `WIFI_ROLE_AP`, `WIFI_AP_SSID`, `WIFI_AP_PASS`, `WIFI_AP_CHANNEL` | STA 接入或 AP 自组网开关与 SoftAP 参数 |
| WiFi 凭据 | `WIFI_SSID`, `WIFI_PASS` | STA 模式账号与密码 |
| 任务参数 | `MICRO_ROS_STACK_SIZE`, `MICRO_ROS_TASK_PRIO`, `TRANSPORT_SETUP_MS`, `ODOM_PUBLISH_MS`, `SYNC_ATTEMPT_MS`, `SYNC_POLL_MS` | 任务栈、发布周期与时间同步 |
| 话题与节点 | `CMD_VEL_TOPIC`, `NODE_NAME`, `ODOM_TOPIC` | `stage02_ros_motion` 使用的 ROS 图元素名称 |
| IMU 与任务 | `IMU_SDA_PIN`, `IMU_SCL_PIN`, `BALANCE_PERIOD_MS`, `BALANCE_STACK_SIZE`, `BALANCE_TASK_PRIO`, `BALANCE_TASK_CORE` | 平衡控制任务的 I2C 引脚与任务参数 |
| 直立环参数 | `UPRIGHT_KP/KI/KD`, `UPRIGHT_PWM_LIMIT`, `UPRIGHT_ZERO_PITCH_DEG` | 直立环 PD 增益、限幅与机械中值 |
| 安全与标定 | `UPRIGHT_ARM_ANGLE_DEG`, `UPRIGHT_FALL_ANGLE_DEG`, `UPRIGHT_CALM_DELAY_MS`, `UPRIGHT_CALIB_CYCLES`, `BALANCE_PRINT_MS` | 起控与倒地阈值、标定采样次数、状态打印周期 |
| 速度环参数 | `SPEED_KP/KI/KD`, `SPEED_OUTPUT_LIMIT` | 速度环 PI 增益与输出限幅; `SPEED_SETPOINT_MM_S`, `SPEED_STEP_MM_S` 仅为历史保留常量 |
| 转向环参数 | `TURN_KP/KI/KD`, `TURN_PWM_LIMIT` | 转向环增益与差模限幅; `TURN_ANGLE_STEP_DEG` 仅为历史保留常量 |
| 无线操控参数 | `CMD_MAX_LINEAR_MM_S`, `CMD_MAX_ANGULAR_DEG_S` | `/cmd_vel` 指令限幅 |
| 雷达转接 | `LIDAR_UART_RX_PIN`, `LIDAR_MOTOR_CTRL_PIN`, `LIDAR_BAUD`, `LIDAR_PWM_FREQ`, `LIDAR_PWM_RES`, `LIDAR_PWM_CHANNEL`, `LIDAR_MOTOR_SPEED`, `BRIDGE_TCP_PORT`, `BRIDGE_RECONNECT_MS` | 雷达串口、PWM 调速与 TCP 透传参数 |
| 桥接任务 | `BRIDGE_STACK_SIZE`, `BRIDGE_TASK_PRIO`, `BRIDGE_TASK_CORE` | 主固件雷达透传任务参数 |

以下内容不纳入配置库, 保留在各固件本地匿名命名空间:

- `EXECUTOR_HANDLES`: 按该固件的订阅与定时器数量取值 (主固件为 3, `stage02_ros_motion` 与 `stage03_balance_teleop` 为 2)。
- `BALANCE_NODE_NAME`: 平衡车固件使用的 `fishbot_balance`, 与 `NODE_NAME` 区分。
- `BalanceState`: 状态机枚举 `kIdle`/`kRunning`, 属于行为逻辑。

网络拓扑字段与 `net_boot.h` 的实现说明见 [docs/tools/network.md](../../docs/tools/network.md)。

## 4. 接口与用法

已有 `config.h` 的机器直接修改 `include/RobotConfig/config.h`。仅新机器首次部署时从镜像复制:

```bash
cp include/RobotConfig/config.example.h include/RobotConfig/config.h
```

固件中包含配置头并使用其中的常量:

```cpp
#include "config.h"

constexpr uint32_t period = LOOP_DELAY_MS;
```

本地调整时只修改 `include/RobotConfig/config.h`, 例如更换 Agent IP、WiFi 凭据、PID 增益或引脚。新增或修改通用常量/配置结构时, 先改 `config.h`, 再同步到 `config.example.h`; 本机专有值只留在 `config.h`, `config.example.h` 保持占位值。

## 5. 注意事项

- 不要把真实凭据提交入库; 只提交 `config.example.h` 占位符。
- `config.h` 中的 PID 参数修改后需要重新编译烧录固件。
- 在线整定使用独立环境 `esp32-s3-devkitc-1-tune`, 只改 RAM 参数; 整定得到的常量需写回 `config.h` 并重新编译生产固件, 用法见 [tuning/README.md](../../tuning/README.md)。
- 配置头为纯头文件目录, `platformio.ini` 的 `build_flags` 显式加入 `-I${PROJECT_DIR}/include/RobotConfig`; 修改目录结构时需同步更新该路径。
