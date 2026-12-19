# 无线操控接口设计

`stage03_balance_teleop` 与主固件通过 micro-ROS over WiFi 接收上位机指令。本文定义指令话题、限幅与串口后备通道; 转向控制律见 [04_turn.md](04_turn.md), 任务划分与并发保护见 [07_fusion.md](07_fusion.md)。

## 1. 话题约定

| 话题 | 类型 | 字段 | 映射 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x` | 速度环目标 $v_{set}$, m/s 换算为 mm/s |
| `/cmd_vel` | `geometry_msgs/Twist` | `angular.z` | 偏航角速度指令 $\omega_{z,set}$, rad/s 换算为 deg/s |
| `/balance_enable` | `std_msgs/Bool` | `data` | `true` 请求武装, `false` 请求解除 |

`/cmd_vel` 的两个分量经限幅后才进入控制环:

$$
|v_{set}| \le \mathrm{CMD\_MAX\_LINEAR\_MM\_S} = 300\ \text{mm/s}, \qquad
|\omega_{z,set}| \le \mathrm{CMD\_MAX\_ANGULAR\_DEG\_S} = 150\ \text{deg/s}
$$

转向角速度指令进入转向环前按 [04_turn.md](04_turn.md) 第 2 节的折算系数转换为目标转角 $\theta_{cmd}$。`angular.z=0` 时 $\theta_{cmd}=0$, 转向环仅剩角速度阻尼项; `linear.x=0` 时速度环目标为 0。

## 2. 串口后备通道

无 WiFi 或 Agent 时保留两个串口命令:

| 命令 | 功能 | 约束 |
| --- | --- | --- |
| `s` | 翻转武装状态 | 等价于翻转 `/balance_enable` |
| `c` | 标定机械中值 | 仅 `kIdle` 状态生效, 非阻塞逐周期采样 |

速度与转向目标不提供串口步进命令, 只能通过 `/cmd_vel` 提供。PID 参数在 `include/RobotConfig/config.h` 修改后重新编译烧录; 整定方法见 [tuning.md](../reproduction/tuning.md)。
