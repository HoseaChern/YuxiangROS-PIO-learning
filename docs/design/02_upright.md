# 直立环控制系统设计

## 1. 模型与假设

研究对象为两轮平衡车绕轮轴的俯仰运动。控制目标是将车体俯仰角稳定在机械中值 $\theta_0$ 附近。变量定义:

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $\theta$ | 相对竖直方向的俯仰角, 后倾为正 | rad (实现中采用 deg) |
| $\omega$ | 俯仰角速度 $\dot{\theta}$ | rad/s |
| $\theta_0$ | 机械中值, 由装配偏差决定 | rad |
| $J$ | 车体绕轮轴的等效转动惯量 | kg·m² |
| $m$ | 车体质量 | kg |
| $l$ | 质心到轮轴距离 | m |
| $g$ | 重力加速度 | m/s² |
| $B$ | 转动阻尼系数 | N·m·s/rad |
| $u$ | 电机 PWM 控制量 | 归一化 PWM |
| $K_u$ | PWM 到轮轴驱动转矩的等效增益 | N·m/PWM |

假设: 车体为刚体, 轮地接触无滑动; 小角度范围内 $\sin\theta\approx\theta$; 电机驱动转矩与 PWM 成线性关系; 忽略传动间隙与轮胎弹性。

倒立摆绕轮轴的运动方程:

$$
J\ddot{\theta} = m g l \sin\theta + K_u u - B\dot{\theta}
$$

小角度线性化并取初值为零, 作 Laplace 变换得:

$$
(J s^2 + B s - m g l)\,\Theta(s) = K_u U(s) + m g l\,\Theta_0(s)
$$

以 $\Theta_0=0$ 为工作点, 从控制量到俯仰角的传递函数为:

$$
G_p(s) = \frac{\Theta(s)}{U(s)} = \frac{K_u}{J s^2 + B s - m g l}
$$

分母常数项为负, 开环对象具有一个右半平面极点, 属于不稳定对象, 必须施加反馈镇定。

## 2. 控制系统框图与传递函数

机械中值 $\theta_0$ 是期望角输入, MPU6050 同时测量 $\theta$ 与 $\omega$。控制器采用比例项加陀螺仪角速度微分项:

$$
u(t) = K_p\left[\theta_0(t)-\theta(t)\right] - K_d\,\omega(t)
$$

由于 $\omega(s)=s\Theta(s)$, 控制器可由两个独立反馈通道表示:

$$
U(s) = K_p\left[\Theta_0(s)-\Theta(s)\right] - K_d s\,\Theta(s)
$$

控制系统框图如下:

```mermaid
flowchart LR
    R["Theta_0(s)"] --> S1(("+/-"))
    S1 -->|"E(s)"| KP["K_p"]
    KP --> S2(("+/-"))
    S2 -->|"U(s)"| GP["G_p(s) = K_u / (J s^2 + B s - m g l)"]
    GP --> Y["Theta(s)"]
    Y -->|"-1"| S1
    Y --> DER["s"]
    DER --> KD["K_d"]
    KD -->|"-1"| S2
```

等价地, 将内环角速度反馈并入控制器:

$$
C_u(s) = K_p + K_d s
$$

系统特征方程为:

$$
1 + C_u(s)G_p(s) = 0
$$

展开并整理:

$$
J s^2 + (B + K_u K_d)s + (K_u K_p - m g l) = 0
$$

由此得到稳定性与动态指标:

$$
K_p > \frac{m g l}{K_u}, \qquad K_d > 0
$$

$$
\omega_n = \sqrt{\frac{K_u K_p - m g l}{J}}, \qquad
\zeta = \frac{B + K_u K_d}{2\sqrt{J(K_u K_p - m g l)}}
$$

$K_p$ 决定闭环刚度与自然频率, 必须大于重力项对应的临界值; $K_d$ 通过速度反馈增加阻尼比。闭环不包含积分项: 直立倒立摆对角度偏差无稳态工作点, 积分器会引入相位滞后并延长失稳响应; 稳态偏差由机械中值 $\theta_0$ 的标定消除。

## 3. 离散化与算法实现

采样周期 $T$ 下, 第 $k$ 个控制周期采用:

$$
u_k = K_p(\theta_0-\theta_k) - K_d\,\omega_k
$$

- 角度输入直接使用 MPU6050 输出的俯仰角, 角速度输入直接使用陀螺仪俯仰角速度, 不对含噪角度做数值差分。
- 若从离散误差差分推导, 有 $e_k-e_{k-1} = -(\theta_k-\theta_{k-1}) = -\omega_k T$, 因此 $D$ 项系数 $K_d T$ 被吸收进实现增益 $K_d$; 修改控制周期后需重新整定增益。
- 角度与角速度在代码中采用 deg 与 deg/s, 因此 $K_p$ 的单位为 PWM/deg, $K_d$ 的单位为 PWM/(deg/s)。
- 输出经过对称限幅 `UPRIGHT_PWM_LIMIT` 后取整为 `int16_t`; 算法由 `PIDController::update_pwm_upright` 实现, 映射关系为 `error = target - input[0]`, `d_error = -input[1]`。

参数与代码符号对应:

| 理论符号 | 配置常量 | 含义 |
| --- | --- | --- |
| $\theta_0$ | `UPRIGHT_ZERO_PITCH_DEG` | 机械中值 |
| $K_p$ | `UPRIGHT_KP` | 比例增益 |
| $K_d$ | `UPRIGHT_KD` | 角速度阻尼增益 |
| $u_{max}$ | `UPRIGHT_PWM_LIMIT` | 输出 PWM 限幅 |

实现位置: `src/stages/stage03_balance_teleop/main.cpp` 与 `src/fishbot_ctrl/main.cpp`。整定方法见 [tuning.md](../reproduction/tuning.md), 接口与运行步骤见 [reproduction/index.md](../reproduction/index.md)。
