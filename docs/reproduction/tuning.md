# 三环串级调参指南

当前固件仅保留三环合一版本 (`stage03_balance_teleop` 与主固件), 不存在独立直立环、独立速度环或独立转向环程序。调参在各环参数集中于 `include/RobotConfig/config.h`, 修改后重新编译烧录。整定前先按 [motor_encoder_tools.md](motor_encoder_tools.md) 完成电机转向自检与编码器脉冲标定。

## 1. 接口与配置方式

| 项 | 方式 |
| --- | --- |
| PID 参数 | 修改 `config.h` 中的 `UPRIGHT_*`、`SPEED_*`、`TURN_*`, 重新编译烧录 |
| 机械中值标定 | `kIdle` 状态串口发送 `c`, 等待 `[CALIB] zero_pitch=... deg` |
| 武装/解除 | `/balance_enable` 话题, 或串口 `s` 翻转 |
| 速度目标 | `/cmd_vel` 的 `linear.x` (m/s) |
| 转向目标 | `/cmd_vel` 的 `angular.z` (rad/s) |
| 状态观测 | 串口周期输出 `state`、`theta`、`omega`、`speed`、`target`、`omega_z`、`delta`、`pwm_L`、`pwm_R` |

参数修改后统一执行:

```bash
pio run -e stage03_balance_teleop -t upload
pio device monitor -e stage03_balance_teleop -b 115200
```

```bash
# 武装
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"

# 零速保持直立
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" -r 10

# 小速度
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.02}, angular: {z: 0.0}}" -r 10

# 小角速度
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.2}}" -r 10
```

## 2. 隔离原则与整定顺序

三环共同运行, 整定某一环时必须把其余环置零以排除耦合。整定顺序固定为: 机械中值 -> 直立环 -> 速度环 -> 转向环。

| 步骤 | 整定对象 | 生效参数 | 必须置零的参数 |
| --- | --- | --- | --- |
| 0 | 机械中值 $\theta_0$ | 无 (仅 `kIdle` 下 `c` 标定) | `UPRIGHT_KP/KD`, `SPEED_KP/KI`, `TURN_KP/KD` 不影响标定; 上电保持 `kIdle` |
| 1 | 直立环 PD | `UPRIGHT_KP`, `UPRIGHT_KD` | `SPEED_KP=SPEED_KI=SPEED_KD=0`, `TURN_KP=TURN_KI=TURN_KD=0`; 整定 Kp 时另置 `UPRIGHT_KD=0`, `UPRIGHT_KI=0` |
| 2 | 速度环 PI | `SPEED_KP`, `SPEED_KI` | `TURN_KP=TURN_KI=TURN_KD=0`; 整定 Kp 时另置 `SPEED_KI=0`; 直立环保持步骤 1 的定值 |
| 3 | 转向环 PD | `TURN_KD` 为有效增益, `TURN_KP` 仅保持正值 | 直立环与速度环保持步骤 1、2 定值; `TURN_KI=0` |
| 4 | 限幅与联调 | `UPRIGHT_PWM_LIMIT`, `SPEED_OUTPUT_LIMIT`, `TURN_PWM_LIMIT`, `CMD_MAX_*` | 三环均已定值, 不再修改增益 |

每次只修改一个增益参数, 修改后重新烧录并记录对应现象。禁止在多个环增益同时变化的情况下判断临界值。

## 3. 直立环整定

### 3.1 隔离配置

```cpp
// config.h 直立环隔离
constexpr float SPEED_KP = 0.0f;
constexpr float SPEED_KI = 0.0f;
constexpr float SPEED_KD = 0.0f;
constexpr float TURN_KP = 0.0f;
constexpr float TURN_KI = 0.0f;
constexpr float TURN_KD = 0.0f;
constexpr float UPRIGHT_KI = 0.0f; // 直立环强制纯 PD
constexpr float UPRIGHT_KD = 0.0f; // 整定 Kp 阶段先置零
```

此配置下速度环输出为 0, 目标倾角保持 $\theta_0$, 转向环输出为 0, 仅直立 PD 作用于电机。

### 3.2 整定步骤

1. 标定机械中值: 上电保持 `kIdle`, 串口发送 `c` 读取标定结果; 也可手扶车体前后缓慢倾斜至临界角取平均得到机械中值。
2. 机械中值持久化: 串口 `c` 标定只更新运行期变量 `zero_pitch_deg`, 掉电后恢复为 `UPRIGHT_ZERO_PITCH_DEG`; 将串口打印的 `[CALIB] zero_pitch` 数值写回 `config.h` 的 `UPRIGHT_ZERO_PITCH_DEG` 并重新编译烧录。
3. Kp 极性: 设 `UPRIGHT_KP` 为非零小值, 手扶车体前倾, 轮子应向倾斜方向 (车头前进方向) 加速追赶; 若方向相反, 对调相应电机 `MOTOR_*_PIN_A/B`, 不在控制律中临时取负。
4. Kp 大小: 保持 `UPRIGHT_KD=0`, 逐步增大 `UPRIGHT_KP` 至出现持续低频大幅度摆动, 记录临界值 $K_{p,crit}$; 工作值按 $K_p=(0.5\sim0.7)K_{p,crit}$ 取值 (经验系数), 重新烧录后确认可稳定直立。
5. Kd 极性: 取非零小 `UPRIGHT_KD`, 手扶车体倾斜时应向倾斜方向追随并抑制角速度; 若阻尼表现为助长摆动, 检查角速度反馈符号。
6. Kd 大小: 固定 Kp, 逐步增大 `UPRIGHT_KD` 至出现高频抖动或电机尖叫前, 记录临界值 $K_{d,crit}$, 取 $K_d=(0.5\sim0.7)K_{d,crit}$。高频抖动时立即断开电机供电。

验收: 松手后车体可稳定直立; 轻推车体后快速回正且回摆不超过 1 至 2 次; 串口 `theta`、`omega`、`pwm_L/R` 收敛, 无持续低频或高频振荡。

## 4. 速度环整定

### 4.1 隔离配置

```cpp
// config.h 速度环隔离
constexpr float TURN_KP = 0.0f;
constexpr float TURN_KI = 0.0f;
constexpr float TURN_KD = 0.0f;
constexpr float SPEED_KI = 0.0f; // 整定 Kp 阶段先置零
// UPRIGHT_* 保持第 3 节定值
```

此配置下转向差模为 0, 仅直立环与速度环串级运行。

### 4.2 整定步骤

1. 编码器相位校验: 架空后手拨一轮, 串口 `speed` 符号应随轮子前进方向变化; 若两轮读数相互抵消或方向相反, 调整对应 `ENC_*_PIN_A/B`。
2. 零速极性: 武装后发布全零 `/cmd_vel`, 手拨一轮, 速度环应使轮子趋于停止; 若轮子越转越快, 先复核编码器相位, 再检查 `SPEED_KP` 符号。
3. Kp 初值: 由 `SPEED_OUTPUT_LIMIT` 与最大工作速度估算 $K_p^v \approx u_{v,max}/v_{max}$。目标速度 0 下逐步增大 `SPEED_KP`, 要求手拨轮后能快速回到 0 且车体直立不漂移; 再发布 `linear.x = 0.02` 验证起步收敛。若输出在极小误差下即达到限幅, 降低 `SPEED_KP`。
4. Ki 整定: 固定 `SPEED_KP`, 从 0 逐步增大 `SPEED_KI` 消除恒速行驶时的稳态速度误差。出现慢周期前后往复 (积分饱和型振荡) 时减小 `SPEED_KI` 或降低 `SPEED_OUTPUT_LIMIT`。
5. 极限检查: 发布 `linear.x` 阶跃 (如 0 -> 0.05 -> 0.1 m/s) 验证无超调失稳; 输出饱和时 `target` 与 `delta` 应仍可被直立环稳定跟踪。

验收: 给定 `linear.x` 后车体速度在有限时间内收敛到目标值附近; 速度纹波小且无持续前后振荡; 目标为 0 时车体原地直立。

## 5. 转向环整定

### 5.1 隔离配置

```cpp
// config.h 转向环隔离
// UPRIGHT_* 与 SPEED_* 保持第 3、4 节定值
constexpr float TURN_KI = 0.0f;
```

直立环与速度环保持开启以维持车体姿态与纵向速度控制; 仅在需要验证纯直线阻尼时发布 `angular.z = 0` 与零线速度, 使转向环输出仅由阻尼项构成。

### 5.2 整定步骤

1. Kd 极性: 设置 `TURN_KP=0`、较小 `TURN_KD`, 手扶转动车体, 偏航角速度 `omega_z` 产生的差模输出应抑制该转动方向。若车体被"帮助"继续转动, 阻尼反馈符号错误。`TURN_KP=0` 时固件不做指令折算, 只保留 `TURN_KD` 的阻尼项。
2. Kd 大小: 固定纵向速度 (如 `linear.x = 0.05`) 且 `angular.z = 0`, 增大 `TURN_KD` 至车体能够抑制自发偏航并直线行驶; 若出现横向抖动则降低 `TURN_KD`。
3. Kp 与转向方向: 设置非零 `TURN_KP` (例如 1.0), 发布 `angular.z = 0.2`; 正指令应使车体左转 (左转为正), 负指令右转。由式 $\Delta=\mathrm{clamp}(K_d^t(\omega_z-\omega_{z,\text{set}}))$ 可知 `TURN_KP` 在折算中抵消, 不单独改变转向响应; 转向快慢与阻尼由 `TURN_KD` 决定。出现抖动或倾斜失衡时降低 `TURN_KD` 或 `TURN_PWM_LIMIT`。
4. 有效增益校验: 修改 `TURN_KD` 后重新验证正负转向方向、零速直线稳定性与角速度跟踪效果; 修改 `TURN_KP` 只用于核对指令折算与最小正值约束, 不期望改变稳态响应。
5. 限幅校验: 将 `angular.z` 设为极大值 (超过 `CMD_MAX_ANGULAR_DEG_S`) 时固件侧限幅生效, 差模输出不超过 `TURN_PWM_LIMIT`, 且不破坏直立平衡。

验收: `angular.z=0` 时车体保持直线且 `omega_z` 有界; 正负角速度指令对应正确转向方向; 无转向引起的俯仰失稳。

## 6. 现象与处理

| 现象 | 优先检查 | 处理 |
| --- | --- | --- |
| 松手即向一侧倒 | `UPRIGHT_KP` 过小或极性反 | 增大 Kp; 校验电机与角度反馈方向 |
| 大幅低频摆动 | `UPRIGHT_KP` 过大或 `UPRIGHT_KD` 不足 | 降低 Kp; 增大 Kd |
| 电机高频尖叫/高频抖动 | `UPRIGHT_KD` 过大 | 立即断电, 降低 Kd |
| 直线持续加速 | `SPEED_KP`/`SPEED_KI` 不足或编码器相位反 | 校验相位; 增大 Kp; 仍存在稳态误差时增大 Ki |
| 缓慢前后周期振荡 | `SPEED_KI` 过大或 `SPEED_OUTPUT_LIMIT` 不当 | 降低 Ki 或限幅 |
| 轻微倾斜即速度打满 | `SPEED_KP` 过大导致输出饱和 | 降低 `SPEED_KP`, 使输出离开限幅区 |
| 无法直线行驶或自发偏航 | `TURN_KD` 不足或 `omega_z` 方向错误 | 增大 `TURN_KD`; 核对 `TURN_KD` 符号 |
| 转向方向反向 | `TURN_KP` 或折算系数符号错误 | 核对 `TURN_KP` 与角速度指令符号约定 |
| 转向时车体失稳 | `TURN_KP`/`TURN_KD` 过大或限幅过大 | 降低增益或 `TURN_PWM_LIMIT` |
| 速度读数恒 0 或两轮抵消 | 编码器 A/B 相接反 | 反接对应编码器 A/B 相 |

更多故障机理与历史处理记录见 [troubleshooting.md](../troubleshooting.md)。

## 7. 安全约束

1. 手动整定时, 每次修改参数后重新编译烧录并重新上电; 不允许在未重新验证极性的情况下直接放开速度或转向指令。
2. 调参全程手扶车体或架空车体, 周围留出足够空间; 高频抖动时立即断开电机供电。
3. 调直立环时速度环与转向环必须置零; 调速度环时转向环必须置零; 不允许三环同时从零增大。
4. 增益修改后记录参数值、串口现象与结果; 参数定值最终写入 `config.h` 并重新构建验证。

主固件另提供可选的有线 USB 串口在线整定环境 `esp32-s3-devkitc-1-tune`, 设计见 [08_auto_tuning.md](../design/08_auto_tuning.md), 使用说明见 [tuning/README.md](../../tuning/README.md)。生产固件默认不包含整定服务; 手动整定流程仍是上电、排障与整定结果的最终验证基线。
