# 三环增益有线在线自整定设计

## 1. 范围与原则

本文定义主固件 `src/fishbot_ctrl` 的有线 USB 串口在线增益整定方案。整定时 PC 通过 USB Type-C 连接 ESP32-S3 的调试串口, 不依赖 WiFi 或 micro-ROS; 生产固件默认不包含整定服务端, 由独立环境 `esp32-s3-devkitc-1-tune` 通过编译宏 `FISHBOT_AUTO_TUNE=1` 开启。

整定器与固件遵守三条边界:

1. 手动整定仍是实车上电与排障的安全基线, 见 [tuning.md](../reproduction/tuning.md); 自动整定只改变运行期 RAM 中的参数, 断电后恢复 `config.h` 编译常量, 最终参数由人工写回 `config.h` 并重新编译。
2. 上位机不导入固件头文件, 不复制三环控制律、限幅或状态机; 固件不包含代价函数、搜索算法或轨迹规划。双方只通过第 4 节的 ASCII 行协议耦合。
3. 控制算法、PWM 限幅、200 Hz 节拍、8 deg 起控窗口、45 deg 倒地保护与手动串口 `s`/`c` 命令保持不变; 整定服务在独立低优先级任务中运行。

范围以主线主固件为准。`stage03_balance_teleop` 只同步修复零增益除法缺陷, 不编入在线整定服务。

## 2. 模型与自由变量

固件三环离散控制律为:

$$
u_v = K_p^v(v_{\text{set}}-v)+K_i^v\sum(v_{\text{set}}-v),\qquad
\theta_{\text{ref}}=\theta_0-u_v, \tag{1}
$$

$$
u_\theta=K_p^\theta(\theta_{\text{ref}}-\theta)-K_d^\theta\dot{\theta},\qquad
u_\psi=K_p^\psi\theta_{\text{cmd}}+K_d^\psi\dot{\psi},\qquad
\theta_{\text{cmd}}=-\frac{K_d^\psi}{K_p^\psi}\omega_{z,\text{set}}. \tag{2}
$$

速度环输出限幅 $\pm$ `SPEED_OUTPUT_LIMIT`, 直立环限幅 $\pm$ `UPRIGHT_PWM_LIMIT`, 转向环限幅 $\pm$ `TURN_PWM_LIMIT`, 均在取整为 `int16_t` 前执行。将式 (2) 的折算关系代入转向环, 对 $K_p^\psi>0$ 有:

$$
u_\psi=\mathrm{clamp}\left(K_p^\psi\left(-\frac{K_d^\psi}{K_p^\psi}\omega_{z,\text{set}}\right)+K_d^\psi\dot{\psi},\ \pm U_{\text{turn}}\right)
=\mathrm{clamp}\left(K_d^\psi(\dot{\psi}-\omega_{z,\text{set}}),\ \pm U_{\text{turn}}\right). \tag{3}
$$

在未把 $\theta_{\text{cmd}}$ 单独限幅的实现中, $K_p^\psi$ 在式 (3) 中抵消, 闭环转向响应只由 $K_d^\psi$ 决定。因此 $K_p^\psi$ 不是独立有效增益: 主线整定保持 $K_p^\psi$ 为基线正值, 只把 $K_d^\psi$ 作为自由变量。当 $K_p^\psi=0$ 时固件不做指令折算: $K_d^\psi>0$ 退化为纯阻尼 $u_\psi=\mathrm{clamp}(K_d^\psi\dot{\psi})$, 两者均为 0 时转向输出为 0; 不再出现 $K_d^\psi/K_p^\psi$ 的无穷大或 NaN。

有效自由变量为五个:

$$
\rho=(K_p^\theta,\ K_d^\theta,\ K_p^v,\ K_i^v,\ K_d^\psi). \tag{4}
$$

整定问题定义为在盒约束内最小化第 5 节试次代价:

$$
\rho^\star=\arg\min_{\rho\in[\rho_{\min},\rho_{\max}]} J(\rho),\qquad
\rho_{\min}>0. \tag{5}
$$

假设:

- 试次开始时小车处于可起控姿态, 且 `config.h` 基线增益能使小车短时稳定直立; 整定只做基线附近的有界改进, 不负责从不稳定状态搜索稳定域。
- 试次时长内环境与电池电压近似不变; 同一候选的重复试次存在测量噪声与初始姿态差异, 搜索采用单次试次比较, 结论必须经人工重复验证。
- 被控对象模型未知也不在线辨识; 代价直接由实测姿态、轮速、偏航率与 PWM 计算。

## 3. 编译隔离与安全约束

### 3.1 编译开关

实际烧录使用的主配置 `config.h` 定义 `FISHBOT_AUTO_TUNE` 默认值为 0, 入库镜像 `config.example.h` 同步同一配置块; `platformio.ini` 的 `esp32-s3-devkitc-1-tune` 环境在继承生产主固件配置的基础上追加 `-DFISHBOT_AUTO_TUNE=1`。生产环境的预处理分支不编入协议解析、队列与整定任务, 控制任务仅在停机时额外清零指令, 转向环增加零增益保护。

### 3.2 固件侧安全边界

| 约束 | 位置 | 作用 |
| --- | --- | --- |
| 参数盒约束 | `src/fishbot_ctrl/main.cpp` `TUNE_PARAMS` | 超界或非有限值由 `@SET` 拒绝 |
| 指令范围 | `lib/AutoTuneSerial` | `@CMD` 仅接受 $\lvert v\rvert\le 0.3$ m/s、$\lvert\omega\rvert\le 2.61799$ rad/s |
| 静止写参 | 协议服务 `@SET` | 仅在控制状态为 `kIdle` 时接受参数修改 |
| 倾角中止 | 上位机 `trial` | $\lvert\theta-\theta_0\rvert\ge 20^\circ$ 立即解除武装并记为失败试次 |
| 链路看门狗 | 固件服务任务 | 经 `@ARM,1` 武装后 1000 ms 内无任何协议帧则清零指令并解除武装 |
| 遥测背压 | 固件服务任务 | 串口发送缓冲不足时丢弃本拍遥测, 保证服务循环能执行看门狗 |
| 失败恢复 | 上位机 CLI | 倒地、倾角中止、链路异常或中断时恢复设备基线参数 |

固件侧参数盒约束为:

| 参数 | 下界 | 上界 |
| --- | --- | --- |
| `upright_kp` | 0 | 60 PWM/deg |
| `upright_kd` | 0 | 5 PWM/(deg/s) |
| `speed_kp` | 0 | 0.2 deg/(mm/s) |
| `speed_ki` | 0 | 0.02 deg/(mm/s·拍) |
| `turn_kp` | 0 | 5 PWM/deg |
| `turn_kd` | 0 | 4 PWM/(deg/s) |

### 3.3 人工安全前提

整定前必须卸下无线遥控依赖, 用可靠支架或手扶限制车体倾倒, 保证 USB 线不卷入车轮。上位机 `tune` 缺省只读取参数并预演, 只有显式添加 `--execute` 才武装并执行真实试次。倒地后立即停止整定, 由人工扶正并检查后再决定是否继续。

## 4. 协议、固件结构与并发

### 4.1 固件模块

| 模块 | 职责 |
| --- | --- |
| `lib/AutoTuneSerial/AutoTuneSerial.*` | 通用协议服务端与 `AutoTuneTarget` 窄接口; 不包含任何本车参数名或 PID 逻辑 |
| `src/fishbot_ctrl/main.cpp` `FishBotTuneTarget` | 参数表、运行期增益块与命令/状态适配; 仅调参环境编译 |
| `control_step` 中的调参钩子 | 应用待生效增益并发布单拍观测快照; 不改变三环计算顺序 |

控制任务仍是 PID 实例的唯一使用者。服务任务只写 `tune_pending` 与 `tune_gains_dirty`, 由控制任务在下一拍开头复制到 PID 并更新 `tune_active`; 观测快照 `tune_sample` 由控制任务写、服务任务经 `tune_mux` 临界区读。服务任务位于 core0、优先级 1、栈 6144 字节, 不占用 core1 的 5 ms 控制节拍。

调参固件中串口接收由服务任务独占: 以 `@` 开头的字节流组装为协议帧; 其它可打印字符 `s`/`c` 放入 8 字节队列, 由 `handle_serial_command` 在控制任务中逐拍取出, 因而手动 `s` 武装与 `c` 中值标定仍然可用。

### 4.2 行协议

所有帧为 ASCII, 逗号分隔, 以 `\n` 结束; 非 `@` 开头的固件日志行由上位机忽略。

上位机到固件:

| 帧 | 语义 |
| --- | --- |
| `@PING` | 心跳; 固件回 `@PONG,<ms>` |
| `@INFO` | 查询协议版本与可调参数名; 回 `@INFO,<ver>,<name>,...` |
| `@GET,<name>` | 查询参数; 回 `@VAL,<name>,<value>` |
| `@SET,<name>,<value>` | 静止状态写参; 回 `@OK,SET` |
| `@ARM,1` 或 `@ARM,0` | 请求武装或解除; 回 `@OK,ARM` |
| `@CMD,<linear_mps>,<angular_rps>` | 写入与 `/cmd_vel` 等价的指令; 回 `@OK,CMD` |
| `@STREAM,<divider>` | 遥测周期为 `divider * 5 ms`; `0` 关闭 |
| `@STOP` | 关闭遥测、清零指令并解除武装 |

固件到上位机:

```text
@OK,SET
@VAL,upright_kp,15
@ERR,RANGE,upright_kp
@T,<seq>,<ms>,<state>,<theta>,<omega_pitch>,<omega_z>,<speed>,<pwm_l>,<pwm_r>,<v_ref>,<w_ref>
```

遥测中 `state` 为 0 表示 `kIdle`、1 表示 `kRunning`; `theta` 是相对机械中值的倾角误差 (deg); `omega_pitch` 与 `omega_z` 分别是陀螺仪俯仰、偏航角速度; `speed` 是编码器运动学线速度 (mm/s); `v_ref` 与 `w_ref` 是限幅后的固件目标值。`@ERR` 的错误码为 `BAD_CMD`、`BAD_ARG`、`UNKNOWN_PARAM`、`RANGE`、`BUSY` 与 `LINK_TIMEOUT`。

`@STREAM,2` 对应 100 Hz 遥测。115200 波特的 8N1 链路理论带宽约 11.5 kB/s, 一条遥测约 65 至 86 字节, 100 Hz 约占 7 至 8.6 kB/s, 加周期日志后仍有余量; `divider=1` 只建议在 USB CDC 实际吞吐足够时使用。

## 5. 代价函数与倒地处理

试次由指令时间表 $\{(t_j, v_j^{\text{ref}}, \omega_j^{\text{ref}})\}$ 定义, 遥测给出每拍实际参考值。单步代价按各物理量容差标称化, 量纲为 1:

$$
c_t=\left(\frac{\theta_t}{\theta_{\text{tol}}}\right)^2+
\left(\frac{\dot{\theta}_t}{\dot{\theta}_{\text{tol}}}\right)^2+
\left(\frac{v_t-v_t^{\text{ref}}}{v_{\text{tol}}}\right)^2+
\left(\frac{\omega_{z,t}-\omega_{z,t}^{\text{ref}}}{\omega_{\text{tol}}}\right)^2+
w_u\left(\frac{|u_{L,t}|+|u_{R,t}|}{2\cdot 100}\right)^2. \tag{6}
$$

稳定完成全部计划时长的试次取执行段平均:

$$
J_{\text{stable}}=\frac{1}{N}\sum_{t=1}^{N} c_t. \tag{7}
$$

若在第 $k$ 拍倒地, 以已执行时长占计划时长的比例 $f\in[0,1]$ 计分:

$$
J_{\text{fall}}=w_f(1+1-f)+f\bar{c},\qquad
\bar{c}=\frac{1}{k}\sum_{t=1}^{k}c_t. \tag{8}
$$

式 (8) 的倒地时刻单调性: 倒地越早 $f$ 越小, 因 $w_f$ 远大于单步代价量级, $J_{\text{fall}}$ 随 $f$ 增大而减小, 故早倒地严格劣于晚倒地; 任意倒地试次满足 $J_{\text{fall}}\ge w_f$, 而稳定试次在默认权重下远小于 $w_f=10^6$。这修复了旧方案“倒地后未执行步记零、均值仍除以 $T$”导致优化器偏好尽早倒地的排序错误。

权重与容差位于 `configs/tuning/balance_online.toml`。同时输出 `theta_rms`、`theta_rate_rms`、速度误差 RMS、偏航率误差 RMS、平均 PWM 与倒地前执行比例, 用于解释代价并检查优化是否以单一指标恶化为代价。

## 6. 搜索算法与阶段隔离

搜索采用对数空间坐标模式搜索, 直接以真实试次为目标函数:

1. 每个阶段先评估一次包含隔离参数的基线试次。
2. 按 `params` 顺序扫描每个参数, 分别尝试乘以 $e^{+\sigma}$ 与 $e^{-\sigma}$ 并截断到配置盒约束; 若某方向改进超过容差则立即接受并更新当前值, 后续参数基于更新后的值继续。
3. 一轮内所有参数均无改进时步长 $\sigma$ 减半; 达到 `max_rounds` 或步长低于 `min_step_fraction` 时停止。
4. 任意候选倒地或触发倾角中止时立即抛出失败, 不再评估后续候选, CLI 回滚到基线。

实际参数与顺序由 `configs/tuning/balance_online.toml` 给定, 与手动整定隔离顺序一致:

| 阶段 | 搜索参数 | 固件中固定/隔离 | 指令场景 |
| --- | --- | --- | --- |
| `upright` | `upright_kp`, `upright_kd` | `speed_kp=speed_ki=turn_kp=turn_kd=0` | 零指令直立 |
| `speed` | `speed_kp`, `speed_ki` | `turn_kp=turn_kd=0`, 直立保持上一阶段 | 0 到 0.06 m/s 阶跃 |
| `turn` | `turn_kd` | 直立与速度保持上一阶段, `turn_kp` 保持基线 | 0.05 m/s 直行中叠加 0.25 rad/s 转向 |

`turn_kp` 不进入搜索的原因见式 (3)。默认配置每阶段最多 $1+R\cdot 2P$ 次试次, $P$ 为阶段有效参数数, $R$ 为轮数, 三个阶段合计最多 33 次, 单次试次含预稳约 3 至 4 s。

## 7. 上位机结构与用法

| 文件 | 职责 |
| --- | --- |
| `tuning/protocol.py` | 行协议编解码与遥测数据结构 |
| `tuning/link.py` | 传输抽象、pyserial 适配、请求/遥测读取 |
| `tuning/session.py` | 设备参数、武装、指令、遥测流与会话操作 |
| `tuning/metrics.py` | 式 (6)-(8) 的标称化代价与指标 |
| `tuning/profile.py` | TOML 配置加载与合法性校验 |
| `tuning/trials.py` | 单次真实试次执行、心跳、倾角中止与安全收尾 |
| `tuning/optimizer.py` | 与设备无关的坐标模式搜索 |
| `tuning/report.py` | 输出可粘贴到 `config.h` 的常量片段 |
| `tuning/cli.py` | `ports`、`info`、`monitor`、`tune` 命令 |

依赖安装、烧录、试跑、正式整定与结果写回步骤见 [tuning/README.md](../../tuning/README.md)。工具输出目录 `tuning_runs/` 保存 `trials.jsonl`（含每次试次的参数、指标与全部遥测样本）、`summary.json` 与基线/最优参数, 失败试次同样保留。

## 8. 验证状态与限制

主机侧单元测试覆盖协议编解码、会话请求、标称化代价、倒地单调性、配置校验、搜索与试次执行器状态收尾, 运行方式见 `tuning/README.md`。固件侧验证以 PlatformIO 编译生产主固件、调参主固件与 `stage03_balance_teleop` 通过为准。

当前未在实车上执行过完整整定流程, 因而以下结论必须由实车试验确认: 默认场景指令幅值是否适合不同电池电压与地面摩擦; 20 deg 倾角中止能否覆盖高速失稳; 单次试次噪声是否足以区分相邻候选; 整定后参数在无线遥控与雷达任务并发时是否保持稳定。搜索只做局部改进, 不保证全局最优, 也不替代手动整定与小速度起步验证。
