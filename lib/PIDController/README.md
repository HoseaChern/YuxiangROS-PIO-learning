# PIDController 库

位置式离散 PID 控制器库, 用于轮速环、直立环与转向环。纯算法层, 仅依赖 `<cstdint>` 与 `<cmath>`, 不依赖 Arduino 或硬件外设。

## 1. 模型与假设

连续时间标准 PID 控制律为:

$$
u(t) = K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \frac{de(t)}{dt}
$$

$$
e(t) = r(t) - y(t)
$$

其中 $r$ 为目标值, $y$ 为测量值, $e$ 为误差。假设采样周期 $T$ 固定, 积分用矩形法近似, 微分用一阶后向差分近似:

$$
\int_0^{t_k} e(\tau)\,d\tau \approx T \sum_{j=1}^{k} e_j, \qquad
\frac{de}{dt}\bigg|_{t_k} \approx \frac{e_k - e_{k-1}}{T}
$$

## 2. 公式推导与变体

代入连续式并令 $K_i' = K_i T$、$K_d' = K_d / T$, 得到离散位置式:

$$
u_k = K_p e_k + K_i' \sum_{j=1}^{k} e_j + K_d' (e_k - e_{k-1})
$$

采样周期被吸收进增益, 三个增益同量纲; 改变控制周期后必须重新整定。库内提供以下变体:

| 变体 | 公式 | 说明 |
| --- | --- | --- |
| `update_pwm` | $u_k = K_p e_k + K_i'\sum e_j + K_d'(e_k-e_{k-1})$ | 数值微分, $D$ 项使用误差差分 |
| `update_pwm_upright` | $u_k = K_p (r - \theta) - K_d \omega$ | 纯 PD, $D$ 项直接取角速度相反数, 避免对角度差分放大噪声 |
| `update_pwm_speed` | $u_k = K_p (v_{set}-v) + K_i'\sum e_j$ | 纯 PI, 无 $D$ 项, 速度调节需要平缓连续 |
| `update_pwm_turn` | $\Delta = K_p \theta_{cmd} + K_d \omega_z$ | 纯 PD 差模转向环, 无积分, 无模式切换 |

效果与参数影响:

- $K_p$ 增大响应加快, 过大导致超调与振荡; 仅比例控制存在稳态误差。
- $K_i'$ 消除稳态误差, 过大引入超调与相位滞后; 积分累加需限幅防饱和。
- $K_d'$ 抑制误差变化趋势, 过大放大噪声并诱发高频振荡。

## 3. 离散化与实现

- 所有增益与状态使用单精度 `float`; 输出先限幅到 $\pm$ `output_limit_`, 再四舍五入为 `int16_t`。
- 积分累加限制在 `INTEGRAL_SUP_LIMIT` (2500) 以内; 积分限幅与输出限幅均使用 `std::fmax`/`std::fmin`。
- `update_pwm_upright` 与 `update_pwm_turn` 不读写积分与误差历史; `update_pwm_speed` 使用积分状态, `update_pwm` 使用完整误差历史。
- `reset()` 清零积分和误差历史; `update_pid()` 只更新增益, 不自动复位状态。
- 静态 `constexpr` 成员在 `.cpp` 中类外定义以兼容 C++11; 成员默认初始化为 `0.0f`。

## 4. 接口与用法

文件: `PIDController.h` 声明类与接口, `PIDController.cpp` 实现算法。

### 4.1 公共接口

| 方法 | 说明 |
| --- | --- |
| `update_pid(float kp, float ki, float kd)` | 设定 $P/I/D$ 增益, 不重置内部状态 |
| `output_limit(float limit)` | 设定对称输出限幅 $\pm$ `limit` |
| `update_target(float target)` | 设定 `update_pwm` 变体的目标值 |
| `update_pwm(float current)` | 数值微分 PID: 输入当前值, 返回限幅后的 PWM |
| `update_pwm_upright(float target, const float inputs[2])` | 直立环纯 PD: `inputs[0]` 为目标角度, `inputs[1]` 为角速度 |
| `update_pwm_speed(float target, float measurement)` | 速度环纯 PI |
| `update_pwm_turn(float target_cmd, float omega_z)` | 转向环纯 PD, 返回差模输出 $\Delta$ |
| `reset()` | 清零内部状态 |

### 4.2 使用示例

```cpp
PIDController speed_pid;
speed_pid.update_pid(0.05f, 0.001f, 0.0f);
speed_pid.output_limit(10.0f);
int16_t speed_output = speed_pid.update_pwm_speed(100.0f, current_speed_mm_s);

PIDController upright_pid;
upright_pid.update_pid(400.0f, 0.0f, 2.0f);
upright_pid.output_limit(300.0f);
const float inputs[2] = {current_angle_deg, gyro_pitch_deg_s};
int16_t pwm_balance = upright_pid.update_pwm_upright(target_angle_deg, inputs);
```

### 4.3 注意事项

- 构造后必须先调用 `output_limit()` 设置限幅, 否则默认限幅为 0, 输出恒为 0。
- 同一实例不要混用多个更新变体, 因为它们共享积分与误差状态; 直立环、速度环、转向环应各用独立实例。
- 串级控制在调用方组合: 例如 `target_angle = zero_pitch - speed_output`, 再作为 `update_pwm_upright` 的 `target` 传入。
- `update_pwm_turn` 的 `target_cmd` 为角度而非角速度, 角速度指令需在调用方按 $-(K_d/K_p)\omega_{z,set}$ 折算。
