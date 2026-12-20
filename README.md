# FishBotCtrl_ESP32

> 配套书籍: 《ROS 2 机器人开发：从入门到实践》（桑欣 著, fishros 出品）.
> 本仓库是第 9 章实体机器人的 ESP32-S3 固件工程: 主固件为两轮自平衡运动控制,
> 通过 micro-ROS 订阅 `/cmd_vel` 与 `/balance_enable`, 经速度环 PI 与直立环 PD
> 串级输出 PWM 驱动电机, 发布 `/odom`, 并兼任激光雷达 TCP 透传。

[English Version](./README_EN.md)

## 仓库地图

```text
include/                    共用头文件
  RobotConfig/              本地主配置 config.h (不入库) 与同步镜像 config.example.h
  NetBoot/                  STA/AP 网络自举与 micro-ROS transport 注册
  SemanticEnums/            语义化枚举
lib/                        私有算法库 (Kinematics, PIDController) 与本地化第三方库
src/fishbot_ctrl/           主固件: stage03 基线融合 stage04 雷达透传与 stage02 里程计发布
src/examples/               4 个参考书代码片段, 内容保持原样
src/tools/                  电机转向自检 (tool01_motor_check) 与编码器标定 (tool02_encoder_calibration)
src/stages/                 4 个递进阶段固件, 每阶段仅保留最终源码
  stage01_motion_bringup    运动学逆解 + PID 轮速闭环
  stage02_ros_motion        micro-ROS 订阅 /cmd_vel 与发布 /odom
  stage03_balance_teleop    三环串级直立控制 + 无线遥控
  stage04_lidar_bridge      雷达 UART 到 TCP 透传 (独立分支)
test/                       pio test 单元测试目录
tuning/                     主线固件有线 USB 串口在线整定上位机 (可选调参环境)
docs/                       设计、复现、调参、排障与参考资料
platformio.ini              主固件、4 示例、4 阶段环境配置
```

## 主固件融合关系

主固件以 `stage03_balance_teleop` 为基线, 保留其三环串级控制、`/cmd_vel` 与
`/balance_enable` 订阅和串口 `s`/`c` 命令; 融合 `stage04_lidar_bridge` 的
`bridge_task` 完成雷达 UART1 到 TCP 的双向透传与电机 PWM 驱动, 该任务复用
`micro_ros_task` 建立的 WiFi 连接; 融合 `stage02_ros_motion` 的里程计发布,
在同一个 micro-ROS 执行器内增加 `/odom` 定时发布器。设计细节见
[docs/design/index.md](docs/design/index.md)。

## 最短自检

```bash
# 准备本地配置 (填写 WiFi 凭据与 Agent IP)
cp include/RobotConfig/config.example.h include/RobotConfig/config.h

# 编译主固件
pio run -e esp32-s3-devkitc-1

# 运行主机单元测试 (若已配置 native 环境)
pio test -d test -e native
```

完整烧录、联调与阶段验证命令见 [docs/reproduction/index.md](docs/reproduction/index.md)。

## 文档索引

库文档: [RobotConfig](include/RobotConfig/README.md)、[Kinematics](lib/Kinematics/README.md)、[PIDController](lib/PIDController/README.md)。

- [docs/index.md](docs/index.md): 阅读路径与文档职责约定
- [docs/design/index.md](docs/design/index.md): 系统架构与专题文档链接
- [docs/reproduction/index.md](docs/reproduction/index.md): 环境、构建烧录、联调与建图导航
- [docs/reproduction/tuning.md](docs/reproduction/tuning.md): 直立环、速度环与转向环调参步骤
- [docs/reproduction/motor_encoder_tools.md](docs/reproduction/motor_encoder_tools.md): 电机转向自检与编码器脉冲标定工具
- [docs/design/08_auto_tuning.md](docs/design/08_auto_tuning.md): 有线串口在线整定协议、安全约束、代价与搜索设计; 使用说明见 [tuning/README.md](tuning/README.md)
- [docs/troubleshooting.md](docs/troubleshooting.md): 构建、网络、雷达与控制故障
- [docs/tools/](docs/tools/): PlatformIO 使用与网络配置
- [docs/references.md](docs/references.md): 原书与库来源

## 参考书对应

| 原书小节 | 本仓库位置 |
| --- | --- |
| 9.2.2 至 9.2.5 | `src/examples/example01_helloworld` 至 `example04_IMU` |
| 9.3.1 至 9.3.4 | `src/stages/stage01_motion_bringup` |
| 9.3.5 至 9.4.3 | `src/stages/stage02_ros_motion` 与主固件 |
| 9.4.1 至 9.4.3 平衡车支线 | `src/stages/stage03_balance_teleop` |
| 9.5.1 驱动并显示雷达点云 | `src/stages/stage04_lidar_bridge` 与主固件 |

## 致谢与许可证

参考书与 fishros 开源库见 [docs/references.md](docs/references.md)。许可证见
[LICENSE](LICENSE)。
