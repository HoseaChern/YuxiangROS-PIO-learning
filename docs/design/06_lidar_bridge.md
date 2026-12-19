# 激光雷达透传设计

## 1. 目标与边界

`stage04_lidar_bridge` 是独立雷达透传分支, 不承担运动控制。它把雷达串口数据流经 WiFi TCP 送到上位机:

```text
雷达 Tx(115200) -> ESP32 UART1 RX -> WiFi TCP client
  -> 上位机 :8889 (ros_serial2wifi) -> /tmp/tty_laser -> ydlidar -> /scan
```

主固件把同一逻辑封装进 `bridge_task` (core0), 与平衡控制任务和 micro-ROS 任务共享 WiFi 连接。

## 2. 接口与资源

| 接口 | 参数 | 说明 |
| --- | --- | --- |
| 雷达 UART | UART1 RX=`LIDAR_UART_RX_PIN`, 115200 8N1, 仅接收 | X2L 只有 Tx 输出, 无数据 RX |
| 雷达电机 | M_CTR=`LIDAR_MOTOR_CTRL_PIN`, LEDC 10 kHz, 8 bit | 占空比 `LIDAR_MOTOR_SPEED` (89/255 约 35%) |
| 上位机链路 | TCP client -> `AGENT_IP_STR:8889` | 上位机 `ros_serial2wifi` 监听并创建 pty |
| 断线重连 | 每 `BRIDGE_RECONNECT_MS` (1000 ms) | 上位机约 5 s 无数据交换即断开 |

硬件接线与供电要求见 [reproduction/index.md](../reproduction/index.md) 第 2 节。M_CTR 是电机调速端而非数据接收端, 雷达 5V 需独立输出且载流能力不低于 1 A。

## 3. 链路机制

### 3.1 pty 从端读者决定 TCP 连接稳定性

`tcp_server` 在 poll 中监听 pty 主端, 异常按断连处理。从端 `/dev/pts/N` 无进程打开时, poll 立即返回 `POLLHUP`, `os.read(master)` 抛 `EIO`, 刚接受的 ESP32 连接在一个 poll 周期内被关闭。只有 `ydlidar` 或测速脚本打开从端后连接才保持, 雷达数据才真正写入 pty。上游实现保持不变: 无读者时继续持有连接会让数据堆满从端队列并阻塞整个节点。

### 3.2 两处字节计数的区别

- ESP32 侧 `[UART]` 计数: `loop()` 无条件读取 UART1 的累计接收量, 只说明雷达在出数, 与网络是否连通无关。
- 上位机 pty 侧字节: 除雷达在出数外还要求存在从端读者。`[UART]` 有数而 pty 无字节通常是无读者, 不是接线或雷达故障; pty 有字节则 UART 必然有数。

### 3.3 数据率与缓冲预算

115200 8N1 每字节 10 位, 净荷上限为 $115200/10 = 11520\ \text{B/s}$。实测雷达数据率约 $6888\ \text{B/s}$, 约占上限 60%, 因此接收 FIFO 溢出是真实风险。设计取 UART RX 缓冲 4096 字节 (`setRxBufferSize` 必须在 `Serial1.begin` 前调用), 每次最多批量转发 512 字节, 避免逐字节写入导致 FIFO 溢出。

## 4. 关键设计决定

| 决定 | 依据 |
| --- | --- |
| 雷达电机由 ESP32 LEDC 驱动, 上位机 `support_motor_dtr: false` | 链路为 TCP/pty 透传, 无 DTR/RTS 处理, 驱动 `setDTR()` 无法到达 ESP32 的 M_CTR |
| UART RX 缓冲 4096 字节, 批量转发 | 满速 6888 B/s 与净捕上限 11520 B/s 同量级, FIFO 溢出即丢帧 |
| 断线后 1 s 重连 | 上位机约 5 s 无数据交换即断开 |
| `frame_id: laser_link` | TF 链 `base_footprint -> base_link -> laser_link` 中雷达坐标系的唯一来源 |
| 包名 `ydlidar`, 参数使用 `--ros-args -p 名:=值` | 包名与参数传递方式影响 launch 解析与节点参数生效 |

## 5. 验证与排障入口

- 验收判据、启动顺序、pty 字节测量方法与清理步骤见 [stage04_lidar_bridge.md](../reproduction/stage04_lidar_bridge.md)。
- 现象与原因速查见 [troubleshooting.md](../troubleshooting.md) 第 3 节。
