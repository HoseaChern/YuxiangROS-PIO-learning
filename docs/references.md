# 参考资料

按主题首次出现的顺序编号。

1. 桑欣. 《ROS 2 机器人开发：从入门到实践》. fishros 出品. 第 9 章实体机器人,
   9.2 至 9.5 节. 本仓库 `src/examples/` 与各阶段固件整理自原书代码片段。
2. Esp32McpwmMotor. <https://github.com/fishros/Esp32McpwmMotor>. 访问日期
   2026-09-10. MCPWM 电机驱动库。
3. Esp32PcntEncoder. <https://github.com/fishros/Esp32PcntEncoder>. 访问日期
   2026-09-10. PCNT 编码器读取库。
4. MPU6050_light. <https://github.com/rfetick/MPU6050_light>. 访问日期
   2026-09-10. MPU6050 姿态解算库; 本地文档见
   `lib/MPU6050_light/documentation_MPU6050_light.pdf`。
5. micro_ros_platformio. <https://github.com/fishros/micro_ros_platformio>.
   访问日期 2026-09-10. micro-ROS PlatformIO 预编译支持。
6. YDLidar X2L 产品资料: 接口线序、波特率与电机 PWM 规格. 硬件资料由用户
   提供; 本工程实际接线与参数以本地主配置 `include/RobotConfig/config.h` 为准, 入库镜像为 `config.example.h`。

## 本地库文档

- `include/RobotConfig/README.md`: 配置模型、配置项分类与使用流程。
- `lib/Kinematics/README.md`: 运动学模型、公式、实现约束与接口。
- `lib/PIDController/README.md`: PID 离散模型、控制变体与接口。
