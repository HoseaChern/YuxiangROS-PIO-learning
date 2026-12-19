# Kinematics 运动学库

纯算法库: 输入左右轮速度或编码器读数, 输出车体速度、左右轮目标速度与里程计位姿。
不依赖 Arduino、编码器对象或定时器, 可在主机上运行单元测试。

## 1. 模型与假设

采用两轮差速运动学模型, 符号定义如下:

| 符号 | 含义 | 单位 |
| --- | --- | --- |
| $v_l, v_r$ | 左、右轮线速度 | mm/s |
| $v$ | 车体线速度 | mm/s |
| $\omega$ | 车体角速度 | rad/s |
| $L$ | 轮间距 `wheel_distance` | mm |
| $s$ | 单编码器脉冲对应的轮子前进距离 | mm/tick |
| $\Delta N_l, \Delta N_r$ | 采样周期内左右编码器脉冲增量 | tick |
| $\Delta t$ | 采样时间间隔 | ms |
| $x, y, \theta$ | 里程计坐标与偏航角 | mm, mm, rad |

假设:

1. 车体为刚体, 两轮轴线共线且轮间距恒定。
2. 车轮纯滚动、无侧滑, 车体运动仅由差速产生。
3. 编码器脉冲增量与轮子前进距离成正比, 比例系数为标定值 $s$。

## 2. 公式推导

正解由左右轮速度得到车体速度:

$$
v = \frac{v_l + v_r}{2}, \qquad \omega = \frac{v_r - v_l}{L}
$$

逆解由车体速度得到左右轮目标速度:

$$
v_l = v - \frac{\omega L}{2}, \qquad v_r = v + \frac{\omega L}{2}
$$

编码器采样将脉冲增量换算为轮速, 其中 $\Delta t_s = \Delta t / 1000$:

$$
v_l = \frac{\Delta N_l \cdot s}{\Delta t_s}, \qquad
v_r = \frac{\Delta N_r \cdot s}{\Delta t_s}
$$

里程计按欧拉积分累积位姿, 实现中先将 $v$ 由 mm/s 换算为 m/s:

$$
\theta_k = \mathrm{wrap}_{[-\pi,\pi]}(\theta_{k-1} + \omega \Delta t_s)
$$

$$
x_k = x_{k-1} + v \cos\theta_k \Delta t_s, \qquad
y_k = y_{k-1} + v \sin\theta_k \Delta t_s
$$

## 3. 离散化与实现

- `update_motor_speed(now, ticks)` 用相邻两次调用之差计算 $\Delta t$ 与 $\Delta N_l, \Delta N_r$; 首次调用只建立基线, 不更新速度; $\Delta t = 0$ 时跳过速度计算以避免除零。
- 采样基线使用函数内 `static` 变量保存, 因此每个 `Kinematics` 实例共享同一组基线; 一个控制周期内只应有一个调用方。
- `kinematics_forward` 在 $L \le 0$ 时将角速度输出置 0, 避免除零产生 `inf`。
- 里程计每次 `update_motor_speed` 后自动刷新, 角度经 `trans_angle_in_pi_` 归一化到 $[-\pi, \pi]$。
- 所有浮点运算使用单精度 `float` 与 `f` 后缀; 静态 `constexpr` 成员在 `.cpp` 中类外定义以兼容 C++11。

## 4. 接口与用法

文件: `Kinematics.h` 声明接口与 `odom_t`, `Kinematics.cpp` 实现算法。

### 4.1 odom_t

| 字段 | 含义 | 实现单位 |
| --- | --- | --- |
| `x` | x 坐标 | mm |
| `y` | y 坐标 | mm |
| `yaw` | 偏航角 | rad |
| `linear_velocity` | 车体线速度 | m/s |
| `angular_velocity` | 车体角速度 | rad/s |

注意: `odom_t` 头文件注释中 `linear_velocity` 标注为 mm/s, 但当前实现已将 mm/s 除以 1000 后存入, 实际单位为 m/s; 使用该字段时应以 m/s 解释。

### 4.2 公共接口

| 方法 | 说明 |
| --- | --- |
| `set_motor_param(float distance_per_tick_mm)` | 设置单脉冲前进距离 $s$, 两轮共用 |
| `set_wheel_distance(float wheel_distance)` | 设置轮间距 $L$ |
| `update_motor_speed(uint64_t now, const int32_t ticks[2])` | 采样编码器读数并刷新轮速与里程计 |
| `kinematics_forward(const float motor_speeds[2], float body_velocities[2])` | 正解: 轮速 -> 车体速度 |
| `kinematics_inverse(const float body_velocities[2], float motor_speeds[2])` | 逆解: 车体速度 -> 轮速 |
| `get_motor_speed(MotorID motor_id) const` | 读取轮速, 单位 mm/s |
| `get_odom()` / `get_odom() const` | 读写或只读访问里程计 |

数组下标约定: `motor_speeds[0]` / `ticks[0]` 为左轮或左编码器, 下标 1 为右侧; `body_velocities[0]` 为线速度 (mm/s), `[1]` 为角速度 (rad/s), 对应枚举 `MotorID` 与 `VelocityID`。

### 4.3 使用示例

```cpp
Kinematics kine;
kine.set_motor_param(0.06f);     // 单脉冲前进 0.06 mm
kine.set_wheel_distance(160.0f); // 轮间距 160 mm

int32_t ticks[2] = {left_ticks, right_ticks};
kine.update_motor_speed(millis(), ticks);

float body_velocities[2] = {200.0f, 0.0f};
float motor_speeds[2];
kine.kinematics_inverse(body_velocities, motor_speeds);

const odom_t& odom = kine.get_odom();
```

### 4.4 注意事项

- 首次调用 `update_motor_speed` 只初始化采样基线, 返回轮速仍为 0。
- 改变轮间距或脉冲当量后, 里程计旧状态不会自动清零。
- 正逆解不检查 `wheel_distance_ <= 0` 的逆解输入, 使用前应先调用 `set_wheel_distance` 设置合法值。
