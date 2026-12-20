# 电机转向自检与编码器标定

`src/tools/` 下恢复了两个独立工具固件, 不依赖 IMU、micro-ROS 与雷达, 用于整定前确认电机接线方向与编码器脉冲当量。

## 1. 电机转向自检 `tool01_motor_check`

功能: `setup()` 初始化两路电机; `loop()` 循环执行正转、反转、停止, 每个阶段保持 `STEP_DELAY_MS`, 转速大小为 `MOTOR_SPEED` (符号见实现):

```text
forward  -> +MOTOR_SPEED, 保持 STEP_DELAY_MS
backward -> -MOTOR_SPEED, 保持 STEP_DELAY_MS
stop     -> 0,            保持 STEP_DELAY_MS
```

源码: `src/tools/tool01_motor_check/main.cpp`。参数 `MOTOR_SPEED` 与 `STEP_DELAY_MS` 在 `include/RobotConfig/config.h` 中配置。

构建与烧录:

```bash
pio run -e tool01_motor_check -t upload
pio device monitor -b 115200
```

安全前提: 架空车体使两轮离地, 或保证周围有足够空间并可随时断电。

验收:

- 串口依次输出 `forward`、`backward`、`stop`, 两轮正转方向均为车体前进方向, 反转反向, 停止后不驱动。
- 若某一轮方向相反, 对调该轮 `MOTOR_*_PIN_A/B` 接线; 若电机不转, 检查供电与引脚配置。

## 2. 编码器标定 `tool02_encoder_calibration`

功能: 初始化两路 PCNT 编码器, 每 `LOOP_DELAY_MS` 打印一次两轮累计脉冲:

```text
tick_left=<左轮 tick>, tick_right=<右轮 tick>
```

源码: `src/tools/tool02_encoder_calibration/main.cpp`, 末尾注释给出单脉冲距离测量公式。设轮径为 $D$ (mm), 手转圈数为 $N$, 转动前后目标轮累计脉冲差为 $\Delta N$, 则单脉冲对应距离为:

$$
l=\frac{N\pi D}{\lvert\Delta N\rvert}\quad(\text{mm/tick}). \tag{1}
$$

构建与烧录:

```bash
pio run -e tool02_encoder_calibration -t upload
pio device monitor -e tool02_encoder_calibration -b 115200
```

标定步骤:

1. 架空车体并保持另一轮静止; 用卡尺或卷尺测量待标定轮直径 $D$ (mm)。
2. 观察串口 tick 输出, 手转待标定轮沿前进方向转 $N$ 整圈, 记录转动前后的脉冲差 $\Delta N$; 前进方向转动时 `tick` 应增大, 若减小则对调该轮 `ENC_*_PIN_A/B` 接线后重测。
3. 将 $D$、$N$、$\Delta N$ 代入式 (1) 计算 $l$。
4. 将 $l$ 写入 `include/RobotConfig/config.h` 的 `DISTANCE_PER_TICK_MM`, 重新编译目标固件。`DISTANCE_PER_TICK_MM` 是本机标定值, 只修改 `config.h`; `config.example.h` 保留占位值。

验证: 用标定后的 `DISTANCE_PER_TICK_MM` 运行 `stage01_motion_bringup` 或主固件, 实际推行已知距离, 里程计累计距离应与实际距离一致。

## 3. 关联文档

- 阶段固件与主固件构建见 [index.md](index.md)。
- 整定顺序与手动调参见 [tuning.md](tuning.md)。
