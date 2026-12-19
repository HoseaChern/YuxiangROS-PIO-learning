# 故障排查

## 1. 构建与上传

PlatformIO 构建、烧录、测试与编译数据库问题见 [platformio.md](tools/platformio.md) 第 6 节。
工程相关的前置条件: 已复制 `include/RobotConfig/config.example.h` 为
`include/RobotConfig/config.h`; 使用 micro-ROS 的环境已通过空 `lib_ignore` 解除
公共段忽略; 环境对应的 `build_src_filter` 指向的目录下存在 `main.cpp`。

## 2. 网络与 micro-ROS

网络拓扑、地址对齐与 Agent 启动见 [tools/network.md](tools/network.md)。常见根因:

- Agent 无会话: 核对 `AGENT_IP_STR` 与本机 IP、UDP 端口 8888、上位机防火墙与 `WIFI_ROLE_AP` 分支。
- 热点或静态地址配置失败: 见 [tools/network.md](tools/network.md) 第 5 节排障速查。
- executor 超时单位错误: rclc 接口参数单位为纳秒, 毫秒必须经 `RCL_MS_TO_NS()` 转换, 见第 4 节记录 6。

## 3. 雷达透传

独立透传方案的接口与机制见 [design/06_lidar_bridge.md](design/06_lidar_bridge.md), 启动顺序与验收见 [stage04_lidar_bridge.md](reproduction/stage04_lidar_bridge.md)。现象速查:

| 现象                                                        | 原因                                                                      | 处理                                                                                                                                                     |
| ----------------------------------------------------------- | ------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `[MOTOR]` 未打印                                            | monitor 接入晚于上电，日志已错过                                          | 按 RST 键重启板子再观察(reproduction/stage04_lidar_bridge.md 2.1)                                                                                        |
| 有 `[MOTOR]` 但电机不转                                     | 5V 带载能力不足 / PWM 脚错                                                | 换 ≥1A 独立 5V 供电，核对 GPIO13(reproduction/index.md 第 2 节)                                                                                          |
| `[UART]` 恒为 0                                             | 供电不足 / Tx 接错脚                                                      | 核对线序 M_CTR→GND→Tx→VCC，确认 5V(reproduction/index.md 第 2 节)                                                                                        |
| `[TCP]` 反复失败                                            | server 未起 / IP 或端口错                                                 | 先启动 tcp_server; 核对 `AGENT_IP_STR` 与本机 `ip -4 addr` 网段一致 (reproduction/stage04_lidar_bridge.md 2.2)                                           |
| `/tmp/tty_laser` 不存在                                     | tcp_server 未起，或 `serial_port` 未生效（链接建在默认 `/tmp/laserport`） | 看 tcp_server 启动日志的实际路径；启动时写 `--ros-args -p serial_port:=/tmp/tty_laser`(reproduction/stage04_lidar_bridge.md 2.2)                         |
| `/tmp/tty_laser` 存在但无字节，或两端反复打印「连接已建立」 | 无进程打开从端，tcp_server 接受后即断开 ESP32                             | 先起 ydlidar；临时测速用 reproduction/stage04_lidar_bridge.md 2.5 脚本（它自身即读者）                                                                   |
| pty 侧测出 0 字节或远小于期望                               | 测量窗口含着 ESP32 重连（≤1 s），或设备未打开                             | 用 reproduction/stage04_lidar_bridge.md 2.5 脚本并只判量级（≥1e4 字节）                                                                                  |
| `ros2 launch` 报包不存在                                    | 包名写成 `ydlidar_ros2`                                                   | 用 `ros2 launch ydlidar ydlidar_launch.py`(reproduction/stage04_lidar_bridge.md 2.3)                                                                     |
| `ros2 topic info /scan` 无发布者                            | 驱动未启动，或 `ydlidar.yaml` 的 `port` 与 tcp_server 实际路径不一致      | 核对两处路径逐字符相同(reproduction/stage04_lidar_bridge.md 2.3)                                                                                         |
| 雷达在转但 `/scan` 空                                       | `support_motor_dtr: true`                                                 | 取 false(design/06_lidar_bridge.md 第 4 节)                                                                                                              |
| `/scan` 频率低或丢帧                                        | UART FIFO 溢出                                                            | `setRxBufferSize(4096)`，须在 `Serial1.begin` 前调用(design/06_lidar_bridge.md 第 4 节)                                                                  |
| `echo` 无输出、rviz 空白                                    | 订阅端默认 Reliable，与发布端 Best Effort 不兼容                          | `echo` 加 `--qos-reliability best_effort`；rviz 该 topic 的 Reliability 选 Best Effort 或预设 Sensor Data(reproduction/stage04_lidar_bridge.md 2.3、2.4) |
| `hz` 报 `unrecognized arguments`                            | `hz` 无 QoS 参数                                                          | 去掉 `--qos-reliability`，`hz` 内部固定 sensor QoS(reproduction/stage04_lidar_bridge.md 2.3)                                                             |
| 重启 tcp_server 后 `/scan` 断流                             | pty 号已变，驱动仍持有旧 `/dev/pts/N`                                     | 先起 tcp_server，再重启 ydlidar(reproduction/stage04_lidar_bridge.md 2.5)                                                                                |

## 4. 控制排障记录

> 此小节用于持续增补调试中遇到的异常现象与排查结论，每条记录包含现象描述与优先排查方向。

### 记录 1：电池供电不足

在当前固件接线方式下，若出现以下现象， **应优先排查电池供电是否充足** ，而非直接调整 PID 参数：

1. 电机响应迟缓，且输出转速随时间衰减或间歇停机；
2. 纯直立环测试中，即使参数能激发振荡，车体也无法在慢速滑动后保持稳定；
3. 软件算法已保证两轮共模/对称输出，两轮动作仍显著不对称。

上述现象的共同根因多为电池供电不足：电压跌落会削弱驱动输出（现象 1）、压缩直立环的调节余量（现象 2），并因左右驱动回路压降不一致而放大两轮差异（现象 3）。排查时先测量电池电压或更换电池，确认供电正常后再进行 PID 整定，避免误判为参数或极性错误。

### 记录 2：Kd 高频尖叫并自晃倒

**现象** ：增大直立环 Kd 至临界附近时，出现电机高频尖叫/剧烈高频抖动，小车会把自己晃倒；该现象在 Kd 越过稳定边界后反复出现。

**结论** ：这是 **预期中的 Kd 临界判据** ，不是极性或参数 bug——与 Kp 临界的大幅低频抖动对称，Kd 越界即高频失稳并最终晃倒。机理三层：

1. **闭环失稳** ：Kd 增益越过离散稳定边界（闭环极点出单位圆），高频模态被激励，几拍内倾角冲出平衡窗口，甚至直接触发 ±45° 倒地保护停机；
2. **噪声放大** ：D 项输入为陀螺原始角速度，Kd 等比放大高频噪声，驱动电机高频细抖——即"尖叫"的直接来源；
3. **非线性整流** ：剧烈高频抖动经电机死区/摩擦等非线性环节整流为单向净推力，把车体"晃出"平衡点，越晃越远直至倒下。

**正确操作** ：加 Kd 全程手扶，临界判据是触碰车体出现的剧烈高频抖动（而非等它自己倒）；一旦尖叫 **立即断电** 记录临界值 → 按 0.6 回退定稿 → 回退后车体应能稳定直立， **不应再晃倒** 。

**回退后仍频繁晃倒的排查优先级** ：

| 排查项    | 方法                                           |
| --------- | ---------------------------------------------- |
| Kp 未回退 | 确认 Kp 已乘 0.6（Kp/Kd 同处临界叠加必然倒）   |
| Kd 极性   | 向哪边倾轮向哪边追，反之极性反（见直立环整定） |
| 机械中值  | 重新 `'c'` 标定 $\theta_0$                     |
| 电池供电  | 电压跌落压缩调节余量（见记录 1）               |

### 记录 3：平放一直前进

**现象** ：平放上电后小车一直向前跑，无法停止。

**根因** ：MPU6050_light 的角度基准是上电校准时刻的姿态——平放上电，平放即恒读 0°，而起控条件 $|\theta - \theta_0| < 8^\circ$ 被永久满足，一上电即闭环；`ZERO_PITCH=0` 未标定真实直立中值 $\theta_0$，P 项恒有偏差输出，车体单向漂移狂奔；前进加速度的反作用力矩使车身后仰，松手即倒。属状态机起控条件设计缺陷导致的误起控。

**结论** ：非参数或增益问题，是起控条件未校验真实姿态。

**修复** ：上电默认停止，串口命令显式控制启停（`'s'`），并在起控前复位控制状态。

**排查优先级** ：若修复后仍复发，依次检查是否已武装、`ZERO_PITCH` 是否经 `'c'` 标定为真实中值。

### 记录 4：速度环限幅饱和致速度打满（Kp 与限幅失配）

**现象** ：启用速度环（`SPEED_KP=1.0`、`SPEED_OUTPUT_LIMIT=10°`）后，扶正起控仅略有倾斜，`speed` 即向相应方向打满（±300 mm/s），车体剧烈前后拉锯、无法收敛；临时把 `SPEED_KP`/`SPEED_KI` 归 0（速度环退化为纯直立环）则稳定直立。

**结论先行** ：极性、编码器相位、直立环均正常；根因是速度环 Kp 与输出限幅失配——工作速度区间几乎全落在饱和区，比例负反馈被限幅剪断，退化为 bang-bang 开关。推导如下。

**① 还原串级公式链** （stage03_balance_teleop 三处代码，参数取自 `config.h`）：

- 速度环（外环，`update_pwm_speed`）：$u = K_p(v_{set}-v)$，且 $|u|\le 10°$；
- 串级嵌套：$\theta_{target}=\theta_0-u$；
- 直立环（内环，`update_pwm_upright`）：$PWM = 13.125(\theta_{target}-\theta)-1.03125\omega$，且 $|PWM|\le 100$。

原地直立 $v_{set}=0$，代入消元得单式（只列 P 项）：

$$u=-K_p\,v,\qquad \theta_{target}=\theta_0+K_p\,v,\qquad PWM=13.125(\theta_0+K_p v-\theta)-1.03125\omega$$

注意量纲：$K_p=1.0\ \text{deg/(mm/s)}$ 意味着 **1 mm/s 的速度偏差被放大成 1° 的倾角指令** 注入直立环，再乘 13.125 变成 PWM。

**② 求饱和点** ：由 $u=-K_p v$ 与外环限幅 $|u|\le 10°$ 得：

$$|v|>10/K_p=10\ \text{mm/s}\ \Longrightarrow\ \text{外环饱和}$$

10 mm/s 约是轮子 1.8 s 才转一圈的龟速，而小车实际工作在 0~300 mm/s——起控瞬间（直立环一推就超过 10 mm/s）即饱和，97% 的工作区落在非线性区，"线性比例调节"只存在于这条窄缝里。

**③ 饱和后系统退化** ：饱和时 $u$ 不再等于 $-K_p v$，而是被钳成恒值 $\pm 10°$——速度反馈 $v$ 从外环公式中消失，外环只剩"判断 $v$ 的符号"的能力：

- $v>10$ → $u\equiv-10°$ → $\theta_{target}\equiv\theta_0+10°$（令车身后仰刹车）；
- $v<-10$ → $u\equiv+10°$ → $\theta_{target}\equiv\theta_0-10°$（令车身前倾加速）。

$\theta_{target}$ 只能在 $\theta_0\pm10°$ 两值间跳变，系统退化为 **继电器（bang-bang）开关控制** 。作用在"位移 = 速度双重积分"这类对象上，bang-bang 不存在收敛平衡点，必然极限环振荡。

**④ 极限环分步成因** ：

1. 略有倾斜 → 直立环以 13~26 PWM 追倾，车身开始加速，不足 0.1 s 即越过 10 mm/s → 外环饱和，$\theta_{target}=\theta_0+10°$；
2. 直立环误差 $+10°$ 输出 $13.125\times10\approx131$ → 钳 100 PWM，全力令车身仰起刹车；
3. 车身仰至 $\theta_0+10°$，重力切向分量 $g\sin10°\approx1.7\ \text{m/s}^2$ 将车拉停，$v$ 回落跌破 10 mm/s → 外环脱饱和，$\theta_{target}$ 弹回 $\theta_0$；
4. 但车身仍后仰（$\theta\approx\theta_0+10°$），直立环误差骤变 $-10°$ → PWM 立即钳 -100，全力反向令车身前倾；
5. 前冲使 $v$ 反向越界 → 外环反向饱和，$\theta_{target}=\theta_0-10°$……如此往复。

$u$ 在 $\pm10°$ 间被符号开关来回打，直立环在 $\pm100$ PWM 间满幅切换，每周期速度都被推到机械极限（±300），观感即"略有倾斜就打满"。

**⑤ 反推正确 Kp** ：线性负反馈要生效，饱和速度必须覆盖工作范围——设在 $v_{max}$ 时才到限幅：

$$K_p = \frac{SPEED\_OUTPUT\_LIMIT}{v_{max}} = \frac{10°}{200\ \text{mm/s}} = 0.05\ \text{deg/(mm/s)}$$

取 0.05 后饱和速度 = 200 mm/s，0~200 mm/s 全程有连续比例修正；10 mm/s 误差仅产生 0.5° 偏移（直立环约 6.5 PWM，温和修正），而非 10° 满幅。

**判别实验** （区分"极性反"与"饱和"）：

1. 手拨轮看符号：前进时 `speed` 为正 → 编码器相位/速度反馈极性正确；
2. 退化验证：临时 `SPEED_KP=0`、`SPEED_KI=0` → 稳定直立 → 直立环正常，问题锁定在速度环参数本身。

**修复** ：`SPEED_KP` 由 1.0 降至 0.05（0.03~0.1 内微调），`SPEED_KI` 先置 0 只调 P，原地直立收敛后再按 KP/200 加回积分。

**与积分饱和的区别** ：本记录是比例增益过大使输出在低误差即撞限幅的"瞬时饱和/bang-bang"，表现为高频来回打满；速查表"慢周期来回拉锯"是 Ki 累积使输出缓慢顶到限幅的积分饱和，表现为慢周期往复。两者机制与对策不同：本记录降 Kp，积分饱和降 Ki 并收紧 `SPEED_OUTPUT_LIMIT`。

### 记录 5：转向环阻尼项符号反（正反馈发散）

**现象** ：转向环 `TURN_KP` 从 0.2 提到 0.75 后，差速终于越过电机死区（46 PWM，轮子能转），但车并不平滑转向，而是"一抖一抖"地转，且 $\omega_z$ 单调发散——从 0 一路飙到 26→35→52→61°/s，`speed` 同步冲高到 99.9 mm/s，最终车身俯仰翻正、$\omega$ 剧变（-41.5°/s）栽倒。

**结论先行** ：差速量、死区判断、`TURN_KP` 方向全部正确；根因是库层 `update_pwm_turn` 的阻尼项符号反了，把本应负反馈的阻尼做成了 **正反馈** 。推导如下。

**① 方向约定** (见 design/04_turn.md 1.2 与差速合成代码)：$\Delta>0\Rightarrow$ 左轮快 $\Rightarrow$ 右转（顺时针），故左转指令取负 $\theta_{cmd}<0\Rightarrow\Delta<0\Rightarrow$ 右轮快 $\Rightarrow$ 车左转；此时 Gyro_Z 读数 $\omega_z>0$（左转 = 正，实测数据既证）。

**② 原公式的正反馈** ：原实现 $\Delta = K_p\theta_{cmd} - K_d\omega_z$。发 `'l'`（$\theta_{cmd}=-30°$）：

- 指令项 $K_p\theta_{cmd}=0.75\times(-30)=-22.5$（左转力矩）；
- 车左转 $\omega_z>0$，阻尼项 $-K_d\omega_z=-0.2\omega_z<0$，与指令项 **同号** （更负）→ 左转更强；
- $\omega_z$ 增大 → 阻尼项更负 → $\Delta$ 更负 → 左转更强 → $\omega_z$ 更大，构成 **正反馈环** ，$\omega_z$ 无界发散直至翻车。

数据佐证：$\omega_z=61.82$ 时 $\Delta=-35$（而非无阻尼的 $-22.5$），正是 $-0.2\times 61.82=-12.36$ 叠加所致，与上式逐点吻合。

**③ 正确符号** ：阻尼项应取 $+K_d\omega_z$，使左转（$\omega_z>0$）时该项为正、抵消负指令项，构成负反馈：

$$\Delta = K_p\theta_{cmd} + K_d\omega_z,\qquad \text{稳态 } \Delta=0\Rightarrow \omega_z = -\frac{K_p}{K_d}\theta_{cmd}$$

**④ 为何 Kp=0.2 时未暴露** ：当时差速仅 8 PWM，低于电机死区，轮子根本不转（$\omega_z$ 恒为 $\approx-9.7$ 的零漂/缓慢漂移，未真正转向），阻尼项只是一个小常数偏置，正反馈环未闭合。`TURN_KP` 调大、轮子转起来后，$\omega_z$ 真正变正变大，正反馈立即爆发——该 bug 一直潜伏到增益越过死区才显形。

**修复** ：

1. 库层 `update_pwm_turn`：`kp_*target_cmd - kd_*omega_z` → `kp_*target_cmd + kd_*omega_z`（`PIDController.cpp`）；
2. `stage03_balance_teleop`/主固件、`config.h`、`PIDController.h` 注释同步改符号；
3. `stage03_balance_teleop`/主固件 角速度折算系数随稳态式取负：$\theta_{cmd} = -(K_d/K_p)\omega_{z,set}$（原 `+Kd/Kp` 会令遥控转向方向反转）；
4. 符号修好后，稳态 $\omega_z=(K_p/K_d)\cdot30°$，`Kp=0.75`、`Kd=0.2` 时约 112°/s 仍偏快，建议后续同步增大 `TURN_KD`（0.4~0.6）把稳态转速压到 40~60°/s。

**判别实验** （区分"正反馈"与"Kp 过大"）：手扶车体，观察 $\omega_z$ 是否随转向 **单调发散** ——若 $\omega_z$ 持续单向增大至翻车（而非围绕某值振荡），即阻尼项正反馈；若 $\omega_z$ 围绕目标转速高频振荡，则是 Kp 过大/阻尼不足（调小 Kp 或加大 Kd）。两者最直观区别：正反馈是 **单调爬升** ，Kp 过大是 **振荡** 。

### 记录 6：micro-ROS 下行指令收不到（executor spin 超时单位笔误）

**现象** ：Agent 会话已建立（`session established`、`create_datareader`×2），主机侧 `ros2 topic pub` 持续发布 `/balance_enable`（含 best_effort QoS）无报错，发布期间 `ros2 topic info` 亦可见固件订阅端点，但串口始终不出现 `[CMD] arm requested`——下行数据未到达 `enable_callback`。

**结论先行** ：QoS（best_effort/volatile）、WiFi、Agent 会话、上位机发布链路全部正常；根因是固件侧 `rclc_executor_spin_some(&executor, 10)` 的超时参数 **单位错误** ——第二个参数是纳秒（`timeout_ns`），`10` 即 10 纳秒。

**机理** ：`spin_some` 的 timeout 逐层传入 `rmw_wait`，在 `rmw_wait.c` 中 `timeout.i32 = rmw_time_total_nsec(wait_timeout) / 1000000ULL`——10 ns / 1 ms = **0 毫秒**。micro-ROS UDP 的数据接收、session 维护、XRCE 消息组装全部发生在 `uxr_run_session_until_data(session, timeout)` 的等待窗口内，timeout = 0 ms 意味着每次 spin **立即返回、来不及从 UDP 读入 Agent 推送的数据**，回调永不触发。

**为何缺失 `[CMD]` 却无任何串口报错** ：`_rclc_default_scheduling` 初始化 `rc = RCL_RET_OK`，且 rmw_wait 的返回码在 spin_some 内被 `RCLC_UNUSED` 丢弃，timeout 时 spin_some 仍返回 OK，故 `if (rc != RCL_RET_OK)` 的"agent session lost"分支永不误触发——数据收不到时固件静默，只能靠回调打印观察。

**判别实验** ：

1. 对比已验证可用的 阻塞式 `rclc_executor_spin` 实现 (内部默认 100 ms 超时) 能正常收发, 而改用 `spin_some(10)` 的固件收不到——差异锁定在 spin 调用方式；
2. `ros2 topic pub --once` 后立即 `ros2 topic info /balance_enable -v` 可见固件订阅端点（Subscription count = 1），排除"固件根本没订阅"。

**修复** ：`rclc_executor_spin_some(&executor, 10)` → `rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10))`（10 ms）。烧录后 `[CMD] arm requested` 立即出现，下行链路打通。教训：rclc 的 timeout 一律按 **纳秒** 传参，毫秒换算必须显式写 `RCL_MS_TO_NS()`，不可裸写数字。

### 记录 7：直立环整定后立刻烧录速度环发生震荡

**背景**: 直立环整定后, 会乘上裕度系数以消除震荡; 因此立刻烧录速度环出现震荡是异常现象.

**修复**: 检查是否错误地引入了速度环微分项. 请确保速度环微分项为0.0f

## 5. 控制现象

直立环、速度环与转向环的异常现象与参数原因见 [tuning.md](reproduction/tuning.md) 的“现象对照速查表”与“调参指南”。
