# 速度环控制系统设计

## 1. 模型与假设

速度环为串级控制外环。被控量为车体纵向线速度 $v$, 控制器输出作为内环直立环的目标倾角修正量 $\Delta\theta_c$。内环直立环已完成镇定, 速度环只在其时间尺度慢于直立环的前提下进行设计。

符号与单位:

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $v$ | 车体线速度 (编码器经运动学正解得到) | mm/s |
| $v_{set}$ | 目标线速度 | mm/s |
| $u_v$ | 速度环输出的角度修正量 | deg |
| $\theta_c$ | 传给直立环的目标倾角 | deg |
| $\theta_0$ | 机械中值 | deg |
| $K_a$ | 单位换算后的纵向加速度增益 | mm/(s²·deg) |
| $K_p^v, K_i^v$ | 速度环比例、积分增益 (已吸收采样周期) | deg/(mm/s), deg/(mm/s·拍) |

小角度平衡车稳态加速度与倾角近似满足 $a = g\tan\Delta\theta \approx g\Delta\theta$。在代码角度单位为 deg、速度单位为 mm/s 时:

$$
K_a = g \cdot \frac{\pi}{180} \cdot 1000 \approx 171.2\ \frac{\text{mm}}{\text{s}^2\cdot\text{deg}}
$$

直立环从目标倾角 $\theta_c$ 到实际倾角 $\theta$ 的闭环传递函数记为 $G_{\theta}(s)$。其带宽高于速度环, 在速度环带宽内可近似为:

$$
G_\theta(s) \approx 1
$$

考虑直立环未建模动态时保留 $G_\theta(s)$ 形式。车体纵向动力学为加速度积分得到速度:

$$
\frac{V(s)}{U_v(s)} = \frac{K_a}{s}\,G_\theta(s)
$$

其中 $U_v(s)$ 为按同一方向折算后的倾角修正量; 代码实现中以 $\theta_c=\theta_0-u_v$ 体现前倾方向。

## 2. 控制系统框图与传递函数

速度环采用比例积分控制:

$$
C_v(s) = K_p^v + \frac{K_i^v}{s}
$$

速度环与内环构成的串级控制系统框图:

```mermaid
flowchart LR
    R["V_set(s)"] --> S1(("+/-"))
    S1 -->|"E_v(s)"| CV["C_v(s) = K_p^v + K_i^v / s"]
    CV -->|"U_v(s)"| TH["G_theta(s)"]
    TH -->|"Delta Theta(s)"| KA["K_a / s"]
    KA --> Y["V(s)"]
    Y -->|"-1"| S1
```

框图从目标速度到实际速度的开环传递函数为:

$$
L_v(s) = \left(K_p^v + \frac{K_i^v}{s}\right)\frac{K_a}{s}G_\theta(s)
$$

取 $G_\theta(s)\approx1$, 闭环传递函数为:

$$
\frac{V(s)}{V_{set}(s)} = \frac{K_a(K_p^v s + K_i^v)}{s^2 + K_a K_p^v s + K_a K_i^v}
$$

特征方程:

$$
s^2 + K_a K_p^v s + K_a K_i^v = 0
$$

与标准二阶系统 $s^2+2\zeta\omega_n s+\omega_n^2=0$ 对比:

$$
\omega_n = \sqrt{K_a K_i^v}, \qquad
\zeta = \frac{K_a K_p^v}{2\sqrt{K_a K_i^v}}
$$

- 比例增益 $K_p^v$ 提供阻尼项, 决定速度响应速度与超调; 过小导致误差收敛缓慢, 过大导致角度指令振荡。
- 积分增益 $K_i^v$ 决定稳态误差消除速度; 积分项提供第二积分环节, 使闭环对阶跃输入具备零稳态误差, 但过大会降低相位裕度并引起慢周期振荡。
- 实际输出受 `SPEED_OUTPUT_LIMIT` 限幅, 控制器在高误差区进入饱和; 限幅值决定了最大倾角修正量, 从而限制最大可用加速度。
- 内环 $G_\theta(s)$ 的相位滞后随 $K_p^v, K_i^v$ 增大而降低速度环稳定裕度, 因此速度环带宽应显著低于直立环带宽。

## 3. 离散化与算法实现

离散位置式 PI 控制器 (增益吸收采样周期 $T$):

$$
u_{v,k} = K_p^v(v_{set,k}-v_k) + K_i^v\sum_{j=1}^{k}(v_{set,j}-v_j)
$$

代码中积分和限制在 `INTEGRAL_SUP_LIMIT` 内, 输出限幅到 $\pm$ `SPEED_OUTPUT_LIMIT` 并四舍五入为 `int16_t`, 随后计算直立环目标:

$$
\theta_{c,k} = \theta_0 - u_{v,k}
$$

速度反馈由编码器脉冲差分经运动学正解得到:

$$
v_k = \frac{v_{l,k}+v_{r,k}}{2}
$$

对应实现为 `PIDController::update_pwm_speed(target, measurement)` 与运动学接口 `update_motor_speed`、`kinematics_forward`。

参数与代码符号对应:

| 理论符号 | 配置常量 | 含义 |
| --- | --- | --- |
| $K_p^v$ | `SPEED_KP` | 比例增益 |
| $K_i^v$ | `SPEED_KI` | 积分增益 |
| $K_d^v$ | `SPEED_KD` | 占位, 速度环不使用微分项 |
| $u_{v,max}$ | `SPEED_OUTPUT_LIMIT` | 输出角度修正限幅 |

实现位置: `src/stages/stage03_balance_teleop/main.cpp` 与 `src/fishbot_ctrl/main.cpp`。整定方法见 [tuning.md](../reproduction/tuning.md)。
