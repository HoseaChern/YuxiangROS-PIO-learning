# 复现与联调

本文档目录按阶段给出可从干净工作区执行的复现步骤。每个阶段文件包含目标、前置条件、构建命令、操作步骤、产物、验收判据与停止条件。

## 1. 阶段文件

| 顺序 | 文档                                                   | 固件环境                 | 目标                                             |
| ---- | ------------------------------------------------------ | ------------------------ | ------------------------------------------------ |
| 基础 | [stage01_motion_bringup.md](stage01_motion_bringup.md) | `stage01_motion_bringup` | 电机、编码器、速度换算、PID 轮速闭环与运动学逆解 |
| 1    | [stage02_ros_motion.md](stage02_ros_motion.md)         | `stage02_ros_motion`     | micro-ROS 连接、`/cmd_vel` 订阅、`/odom` 发布    |
| 2    | [stage03_balance_teleop.md](stage03_balance_teleop.md) | `stage03_balance_teleop` | 三环串级直立控制与无线遥控                       |
| 3    | [stage04_lidar_bridge.md](stage04_lidar_bridge.md)     | `stage04_lidar_bridge`   | 雷达 UART 到 TCP 透传与电机 PWM                  |
| 4    | [main_firmware.md](main_firmware.md)                   | `esp32-s3-devkitc-1`     | 主固件融合：平衡控制 + 里程计 + 雷达透传         |
| 5    | [mapping_navigation.md](mapping_navigation.md)         | 主固件 + 上位机          | TF、建图、保存地图与导航                         |

示例环境 `example01_helloworld`、`example02_LED`、`example03_Ultrasound`、`example04_IMU` 用于参考书章节验证; 工具环境 `tool01_motor_check` 用于电机转向自检, `tool02_encoder_calibration` 用于编码器脉冲读取与标定, 操作与判据见 [motor_encoder_tools.md](motor_encoder_tools.md)。构建方式与阶段固件相同。

## 2. 环境与配置

硬件: ESP32-S3-DevKitC-1, PlatformIO, Arduino framework; 上位机 ROS 2 Jazzy。接线:

| 器件     | 左 (Motor/Encoder 0) | 右 (Motor/Encoder 1) |
| -------- | -------------------- | -------------------- |
| 电机 PWM | GPIO 5 / 4           | GPIO 6 / 7           |
| 编码器   | GPIO 16 / 15         | GPIO 17 / 18         |

| 雷达 (YDLidar X2L) | 接到 ESP32-S3      | 说明                     |
| ------------------ | ------------------ | ------------------------ |
| VCC                | 电源 5V (独立 ≥1A) | 供电正极                 |
| GND                | GND                | 供电地                   |
| Tx                 | GPIO14 (UART1 RX)  | 数据仅雷达到主控         |
| M_CTR              | GPIO13 (LEDC PWM)  | 电机调速端, 非数据接收端 |

| MPU6050 (I2C) | 接到 ESP32-S3 | 说明          |
| ------------- | ------------- | ------------- |
| SDA           | GPIO10        | `IMU_SDA_PIN` |
| SCL           | GPIO9         | `IMU_SCL_PIN` |

共用编译期常量位于 `include/RobotConfig/config.h`, 它是实际编译烧录使用的主配置; `config.example.h` 是它的入库占位镜像。已有 `config.h` 的机器直接修改 `config.h`, 通用常量与配置结构变更再同步到 `config.example.h`。仅新机器首次部署从镜像复制:

```bash
cp include/RobotConfig/config.example.h include/RobotConfig/config.h
```

按实际部署修改 `config.h` 中的 WiFi 凭据、`AGENT_IP_STR`、`WIFI_ROLE_AP`、引脚与 PID 参数; `config.example.h` 只保留占位值。

## 3. 编译与烧录通用命令

```bash
# 主固件
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
pio device monitor -e esp32-s3-devkitc-1 -b 115200

# 任意阶段或示例环境
pio run -e <env>
pio run -e <env> -t upload
pio device monitor -e <env> -b 115200

# 主机单元测试
pio test -d test -e native
```

环境与源码目录对应关系:

| 环境名                   | 源码目录                            |
| ------------------------ | ----------------------------------- |
| `esp32-s3-devkitc-1`     | `src/fishbot_ctrl`                  |
| `example01_helloworld`   | `src/examples/example01_helloworld` |
| `example02_LED`          | `src/examples/example02_LED`        |
| `example03_Ultrasound`   | `src/examples/example03_Ultrasound` |
| `example04_IMU`          | `src/examples/example04_IMU`        |
| `stage01_motion_bringup` | `src/stages/stage01_motion_bringup` |
| `stage02_ros_motion`     | `src/stages/stage02_ros_motion`     |
| `stage03_balance_teleop` | `src/stages/stage03_balance_teleop` |
| `stage04_lidar_bridge`   | `src/stages/stage04_lidar_bridge`   |

每个 ESP32 环境通过 `build_src_filter` 只编译自身源码目录; 使用 micro-ROS 的环境 (`stage02_ros_motion`、`stage03_balance_teleop`、主固件) 通过空 `lib_ignore` 解除公共段对 `micro_ros_platformio` 的忽略。

## 4. 上位机公共准备

网络拓扑搭建与 `AGENT_IP_STR` 对齐见 [tools/network.md](../tools/network.md)。每个 ROS 2 终端先执行:

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/YuXiangROS/Chap9/Robot_ws/install/setup.bash
```

启动 micro-ROS Agent:

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

启动雷达桥 `ros_serial2wifi` 的命令见 [stage04_lidar_bridge.md](stage04_lidar_bridge.md) 与 [mapping_navigation.md](mapping_navigation.md)。

## 5. 终止与安全约定

- 控制固件 (`stage03_balance_teleop`、主固件) 上电默认 `kIdle`, PWM 输出为 0; 只有在武装后且姿态处于机械中值窗口内才输出 PWM。
- 需要立即停机时发送 `/balance_enable` false 或在串口发送 `s`; 倾倒保护阈值由 `UPRIGHT_FALL_ANGLE_DEG` 控制。
- 雷达 5V 电源必须与主控共地并能独立提供不小于 1A 电流; 雷达电机旋转前确认车体已固定或架空。
- 烧录前关闭占用串口的 `pio device monitor`; 若无法识别串口, 先执行 `pio device list`。
