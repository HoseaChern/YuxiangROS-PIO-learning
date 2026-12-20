# 转向环控制系统设计

## 1. 模型与假设

研究对象为两轮差速车体绕竖直轴的偏航运动。转向控制以偏航角速度 $\omega_z$ 为反馈量, 通过左右轮 PWM 的差模分量产生转向力矩。

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $\psi$ | 偏航角, 左转为正 | rad |
| $\omega_z$ | 偏航角速度 $\dot{\psi}$ | rad/s (实现中为 deg/s) |
| $\Delta$ | 左右轮 PWM 差模分量 | PWM |
| $base$ | 左右轮共模基础 PWM (直立环与速度环输出) | PWM |
| $J_z$ | 绕竖直轴等效转动惯量 | kg·m² |
| $B_z$ | 偏航阻尼系数 | N·m·s/rad |
| $K_\Delta$ | 差模 PWM 到偏航力矩的等效增益 | N·m/PWM |
| $\theta_{cmd}$ | 目标转角指令 | deg |
| $\omega_{z,set}$ | 遥控角速度指令 | deg/s |
| $K_p^t, K_d^t$ | 转向环比例、阻尼增益 | PWM/deg, PWM/(deg/s) |

假设: 左右轮参数对称; 轮胎侧向力与地面摩擦在线性范围内; 车体俯仰运动与偏航运动解耦; 左右轮速度差与偏航力矩成正比。

偏航动力学方程:

$$
J_z\dot{\omega}_z = -K_\Delta \Delta - B_z\omega_z
$$

负号来源: 定义 $\Delta>0$ 时左轮加速、右轮减速, 车体产生顺时针 (右转) 力矩, 而左转偏航角速度为正。零初值 Laplace 变换得:

$$
\frac{\Omega_z(s)}{\Delta(s)} = -\frac{K_\Delta}{J_z s + B_z}
$$

## 2. 控制系统框图与传递函数

转向控制律采用 "开环转角指令 + 角速度阻尼" 的单一 PD 结构:

$$
\Delta(s) = K_p^t\,\Theta_{cmd}(s) + K_d^t\,\Omega_z(s)
$$

遥控角速度指令 $\\omega_{z,set}$ 通过稳态折算系数转换为目标转角:

$$
\Theta_{cmd}(s) = K_f\,\Omega_{z,set}(s), \qquad K_f = -\frac{K_d^t}{K_p^t}
$$

控制系统框图:

```mermaid
flowchart LR
    R["Omega_z,set(s)"] --> KF["K_f = -K_d^t / K_p^t"]
    KF -->|"Theta_cmd(s)"| KP["K_p^t"]
    KP --> S(("+"))
    Y["Omega_z(s)"] --> KD["K_d^t"]
    KD --> S
    S -->|"Delta(s)"| GP["-K_Delta / (J_z s + B_z)"]
    GP --> Y
```

由框图写出闭环关系:

$$
\Omega_z(s) = -\frac{K_\Delta}{J_z s+B_z}
\left(K_p^t K_f\Omega_{z,set}(s) + K_d^t\Omega_z(s)\right)
$$

将 $K_p^t K_f = -K_d^t$ 代入:

$$
\Omega_z(s)\left(1 + \frac{K_\Delta K_d^t}{J_z s+B_z}\right)
= \frac{K_\Delta K_d^t}{J_z s+B_z}\,\Omega_{z,set}(s)
$$

闭环传递函数为:

$$
\frac{\Omega_z(s)}{\Omega_{z,set}(s)}
= \frac{K_\Delta K_d^t}{J_z s + B_z + K_\Delta K_d^t}
= \frac{1}{\tau_t s + 1}
$$

时间常数:

$$
\tau_t = \frac{J_z}{B_z + K_\Delta K_d^t}
$$

- 阻尼项 $K_d^t$ 的符号与偏航反馈构成负反馈, 极点位于 $s=-(B_z+K_\Delta K_d^t)/J_z$; $K_d^t$ 增大时时间常数减小、阻尼增强。
- 比例项 $K_p^t$ 在折算中抵消: 将 $K_f=-K_d^t/K_p^t$ 代入限幅前的控制律得 $\Delta=K_d^t(\omega_z-\omega_{z,set})$, 闭环传递函数与稳态角速度只由 $K_d^t$ 决定; $K_p^t$ 仅用于构造折算比例并须为正, 不是独立有效增益。整定只需改变 $K_d^t$, 修改 $K_p^t$ 后核对方向与正值即可。
- 模型为一阶低通, 不存在积分环节; 负载扰动或左右轮差异引起的稳态偏航由阻尼项抑制。

差模与共模合成:

$$
pwm_L = base + \Delta, \qquad pwm_R = base - \Delta
$$

## 3. 差速运动学与约束

两轮差速运动学给出偏航角速度与左右轮线速度的关系:

$$
\omega_z = \frac{v_r - v_l}{L}
$$

其中 $L$ 为轮间距。车体线速度与左右轮速度满足:

$$
v = \frac{v_l + v_r}{2}
$$

纯差速转向依赖左右轮速度差, 存在轮胎侧滑、轮径差异与编码器分辨率限制; 六轴 IMU 没有绝对航向基准, 长期转向角存在积分漂移。因此当前设计采用角速度阻尼与开环转角指令, 不构成绝对航向闭环; 若需要精确定向, 需引入外部航向传感器或上位机闭环。

## 4. 离散化与算法实现

采样周期 $T$ 下, 转向环每个控制周期计算:

$$
\Delta_k = K_p^t\,\theta_{cmd,k} + K_d^t\,\omega_{z,k}
$$

$$
\theta_{cmd,k} = -\frac{K_d^t}{K_p^t}\,\omega_{z,set,k}
$$

将第二式代入第一式, 限幅前有:

$$
\Delta_k = K_d^t\left(\omega_{z,k}-\omega_{z,set,k}\right).
$$

输出先限幅到 $\pm$ `TURN_PWM_LIMIT`, 再四舍五入为 `int16_t`; 差模与共模在整数域合成后驱动左右电机。角度与角速度在代码中采用 deg 与 deg/s, 因此 $K_p^t$ 单位为 PWM/deg, $K_d^t$ 单位为 PWM/(deg/s)。转向环无积分项, `TURN_KI` 仅占位。$K_p^t=0$ 时固件不做指令折算: $K_d^t>0$ 退化为纯阻尼 $\Delta_k=\mathrm{clamp}(\pm K_d^t\omega_{z,k})$, 两者均为 0 时输出为 0, 避免 $K_d^t/K_p^t$ 出现无穷大或 NaN。

参数与代码符号对应:

| 理论符号 | 配置常量 | 含义 |
| --- | --- | --- |
| $K_p^t$ | `TURN_KP` | 目标转角指令增益 |
| $K_d^t$ | `TURN_KD` | 偏航角速度阻尼增益 |
| $K_i^t$ | `TURN_KI` | 占位, 不参与计算 |
| $\Delta_{max}$ | `TURN_PWM_LIMIT` | 差模输出限幅 |
| $\omega_{z,max}$ | `CMD_MAX_ANGULAR_DEG_S` | 遥控角速度指令限幅 |

实现位置: `PIDController::update_pwm_turn` 与 `stage03_balance_teleop`/主固件的控制流程。指令限幅与串口后备见 [05_teleop.md](05_teleop.md); 整定方法见 [tuning.md](../reproduction/tuning.md)。
