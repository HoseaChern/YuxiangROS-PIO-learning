# stage04_lidar_bridge 独立透传复现

方案、接口与链路机制见 [../design/06_lidar_bridge.md](../design/06_lidar_bridge.md); 硬件接线见[index.md](index.md) 第 2 节。

## 1. 目标与验收

**目标** ：不动运动控制，用独立透传固件 `stage04_lidar_bridge` 打通雷达数据全链路：

```text
雷达 Tx(115200) -> ESP32 UART1 RX(GPIO14) -> WiFi TCP client
  -> 上位机 :8889 (ros_serial2wifi) -> /tmp/tty_laser -> ydlidar -> /scan
```

**验收 4 项，全部满足才算独立透传验证通过** ：

| 编号 | 验收项       | 判据                                                                                                 | 观测位置      |
| ---- | ------------ | ---------------------------------------------------------------------------------------------------- | ------------- |
| 1    | 雷达出数据   | `[UART]` 计数稳定在数千字节量级（判据含义见 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.2） | 下位机串口    |
| 2    | 双向链路建立 | `[TCP] 已连接` 与上位机 client 接入日志同时出现                                                      | 两端串口/终端 |
| 3    | 虚拟串口就绪 | `/tmp/tty_laser -> /dev/pts/N`（路径来源见 2.2）                                                     | 上位机终端    |
| 4    | 话题出数     | `ros2 topic hz /scan` 持续出数，约 13.7 Hz                                                           | 上位机终端    |

数据率预算、缓冲大小与两处字节观测点的区别见 [../design/06_lidar_bridge.md](../design/06_lidar_bridge.md) 第 3 节。

## 2. 调试过程（按启动顺序）

> 原则：先验证雷达本身，再逐跳验证链路，最后才看 `/scan`。
> 顺序一句话：**先烧录并观察下位机 → 再起上位机 tcp_server → 最后起雷达驱动**。

**网络前置** ：ESP32 与上位机须处于同一子网，且固件 `AGENT_IP_STR`(STA 与 AP 两套地址见 `config.example.h`)等于上位机在该子网中的 IP；建网与 `nmcli` 配置见
[../tools/network.md](../tools/network.md) 第 3 节。网络只影响第 2 步及之后，2.1 的两项判据只看板子本身。

**终端分工** （后面按此编号引用，每个常驻进程独占一个终端）：

| 终端   | 位置            | 工作目录                                    | 承担步骤           |
| ------ | --------------- | ------------------------------------------- | ------------------ |
| 下位机 | 本仓库根目录    | `FishBotCtrl_ESP32`                         | 2.1 烧录与串口监视 |
| 终端 1 | 上位机 Robot_ws | `~/Documents/ROS/YuXiangROS/Chap9/Robot_ws` | 2.2 tcp_server     |
| 终端 2 | 上位机 Robot_ws | 同上                                        | 2.3 ydlidar 驱动   |
| 终端 3 | 上位机任意目录  | 任意                                        | 2.3 话题验证命令   |

### 2.0 判读前提（两条实现约束）

日志判读依赖两条约束，机制与实测依据见 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1、[06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.2：

- 只有存在进程打开 `/tmp/tty_laser`（pty 从端）时，tcp_server 才保持与 ESP32 的连接；
  无读者期间每接受一个连接即关闭，两侧表现为反复打印「连接已建立」；
- `[UART]` 的数值只反映「雷达 → UART1」，与网络状态无关；该行末尾的 `TCP 未连/已连` 仅作旁证。

### 2.1 第 1 步：烧录 stage04_lidar_bridge，先观察雷达是否出数据

下位机终端（本仓库根目录）：

```bash
pio run -e stage04_lidar_bridge -t upload
pio device monitor -e stage04_lidar_bridge -b 115200
```

`-b 115200` 不可省略：`platformio.ini` 未声明 `monitor_speed`，`pio device monitor` 默认
9600，与固件的 `SERIAL_BAUD`不一致时只能看到乱码。

**先观察下位机** ：这一步只看雷达与接线，上位机无需任何操作（无需热点、无需 tcp_server）。

| 日志                                    | 含义                                        | 判定                        |
| --------------------------------------- | ------------------------------------------- | --------------------------- |
| `[MOTOR] ... duty=89`                   | M_CTR PWM 已输出，雷达电机应转              | 电机不转查供电与 PWM 脚     |
| `[UART] 最近 2s 收到 N 字节 (TCP 未连)` | N 稳定在数千 = 雷达数据已进 UART1           | N 恒 0 查 5V 供电与 Tx 接线 |
| `[UART] 最近 2s 收到 N 字节 (TCP 已连)` | 同上；`TCP 已连` 只说明此刻连接处于保持状态 | 不以 TCP 状态作判据         |

`[UART]` 的读取与计数在 `loop()` 第 0 步无条件执行，先于 WiFi/TCP 逻辑
(判据含义见 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.2)，故 WiFi 未连、上位机未起时同样可观测，
判据就是「N 稳定在数千」。

**`[MOTOR]` 只在上电时打印一次** (在 `setup()` 中完成)，而
`pio device monitor` 通常晚于上电才连上串口，日志可能已错过。若没看到 `[MOTOR]`，
**按下开发板 RST 键重启** ，让串口监视器捕获完整启动日志，再观察电机是否起转。

### 2.2 第 2 步：下位机上电运行，上位机先启动 tcp_server

**下位机侧** （无需手动操作）：第 1 步烧录后板子即上电运行，固件自动连 WiFi 并作为 TCP
client 周期性重连上位机 8889（失败每 `BRIDGE_RECONNECT_MS` 重试一次）；中途断电/重启后
自动重新发起连接。唯一前提是板子保持上电、串口监视器保持打开。

**上位机侧** ：先启动 TCP server（等 ESP32 来连），上位机终端 1：

```bash
source /opt/ros/jazzy/setup.bash
source ~/Documents/ROS/YuXiangROS/Chap9/Robot_ws/install/setup.bash
ros2 run ros_serial2wifi tcp_server \
  --ros-args -p serial_port:=/tmp/tty_laser -p tcp_port:=8889
```

**参数必须写成 `--ros-args -p 名:=值`** ：`serial_port`、`tcp_port` 是 ROS 参数
（`tcpserver.py:17-18`），不是命令行开关。`ros2 run` 把可执行文件之后的裸参数原样交给进程，
而 rclpy 只解析 `--ros-args` 段，故裸的 `--serial_port /tmp/tty_laser` 不会成为参数值，节点
静默使用默认值 `/tmp/laserport`：现象是符号链接建在 `/tmp/laserport`，`/tmp/tty_laser`
始终不存在。节点启动日志打印的路径即实际生效路径，用它核对参数最直接。

**为什么先起 tcp_server** ：ESP32 是 TCP client，连不存在的 server 只会反复失败重试，
server 必须先就位（ESP32 侧无需干预，固件按 `BRIDGE_RECONNECT_MS` 自动重试）。

**再观察（按顺序核对四处）** ：

| 检查点   | 命令或位置              | 预期                                                                                                                       |
| -------- | ----------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| 参数生效 | tcp_server 启动日志     | `已映射到串口设备:/tmp/tty_laser`                                                                                          |
| 监听就绪 | `ss -tlnp \| grep 8889` | `0.0.0.0:8889` 处于 LISTEN                                                                                                 |
| pty 就绪 | `ls -l /tmp/tty_laser`  | `/tmp/tty_laser -> /dev/pts/N`                                                                                             |
| 两端可见 | 下位机串口 / 上位机日志 | `[TCP] 已连接` 与 `来自(...)的连接已建立`（尚无读者时反复出现，见 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1） |

### 2.3 第 3 步：最后启动雷达驱动，验证 /scan（独立透传验证成功标志）

上位机终端 2：

```bash
ros2 launch ydlidar ydlidar_launch.py
```

**包名是 `ydlidar`，不是 `ydlidar_ros2`** 。三处判据一致：`package.xml` 的
`<name>ydlidar</name>`；launch 文件内 `get_package_share_directory('ydlidar')`
（`ydlidar_launch.py:29`）；可执行文件位于 `install/ydlidar/lib/ydlidar/ydlidar_node`。
包名写错时 `ros2 launch` 直接报包不存在。可用 `ros2 pkg list | grep ydlidar` 核对。

**为什么最后启动** ：两个必要条件。

1. **`/tmp/tty_laser` 必须由 tcp_server（第 2 步）创建并指向当前 pty 从端** ：tcp_server
   每次启动都重建 pty，若先起 ydlidar 再起 tcp_server，驱动持有的 fd 指向已被删除的旧
   `/dev/pts/N`，表现为设备打不开或读到 EOF（2.5）。
2. **从端必须先有读者，tcp_server 才保持与 ESP32 的连接** （[06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1）。ydlidar 自身即该读者：
   它打开从端后，下位机经历一次显式重连（≤ `BRIDGE_RECONNECT_MS` 1000 ms，`BRIDGE_RECONNECT_MS`）
   并恢复送数，故驱动侧首帧晚到约 1 s，`laser.initialize()` 的重试窗口需覆盖这段等待
   （实测可正常通过）。

**驱动读取的参数** ：launch 默认加载 `install/ydlidar/share/ydlidar/params/ydlidar.yaml`，
与本链路相关的三项为 `port: /tmp/tty_laser`、`frame_id: laser_link`、
`support_motor_dtr: false`（依据见 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 第 4 节）。`port` 必须与 tcp_server 实际生效的
`serial_port` 逐字符相同，否则驱动报设备打不开。

**独立透传验证成功标志（命令行订阅到数据即通过）**：

| 命令                                                  | 预期               | 判定                                 |
| ----------------------------------------------------- | ------------------ | ------------------------------------ |
| `ros2 topic info /scan -v`                            | Publisher count: 1 | 为 0 说明驱动未起或包名/路径错       |
| `ros2 topic hz /scan`                                 | 约 13.7 Hz         | 无输出说明无发布者；偏低查 FIFO 溢出 |
| `ros2 topic echo /scan --qos-reliability best_effort` | ranges 有非零值    | 全为 0 说明链路未通                  |

**QoS 不匹配（最容易踩的坑）** ：ydlidar 发布 `/scan` 用 `rclcpp::SensorDataQoS()`，即
reliability=Best Effort + history=Keep Last 5（`ydlidar_node.cpp`），而 CLI 与 rviz2 的
默认订阅是 Reliable，两者不兼容，现象为命令无输出或 rviz 空白且不报错。处理方式：

```bash
ros2 topic echo /scan --qos-reliability best_effort   # echo 支持该参数, 必须显式指定
ros2 topic hz /scan                                   # hz 不接受 QoS 参数, 直接运行
```

`ros2 topic hz` 的订阅把 QoS 硬编码为 `qos_profile_sensor_data`（Jazzy 的
`ros2topic/verb/hz.py:268`），其 `add_arguments` 未定义任何 `--qos-*` 选项，传入即报
`ros2: error: unrecognized arguments`；故 hz 天然是 Best Effort，无需也无法指定。

### 2.4 第 4 步（可选）：rviz2 可视化辅助验证

rviz2 不是验收项，仅用于确认点云轮廓与雷达安装朝向：

1. 启动 `rviz2`；
2. Global Options → Fixed Frame 改为 `laser_link`（与 `ydlidar.yaml` 的 `frame_id` 一致）；
3. Displays → Add → By topic → 选择 `/scan`（LaserScan）→ OK；
4. 展开刚添加的 LaserScan 项 → Topic → 把 Reliability 从 Default 改为 Best Effort（预设项
   "Sensor Data" 即 Best Effort + Keep Last 5，选它等价）。不改则一直空白且无任何报错。

至此独立透传验收 4 项全部满足。

### 2.5 pty 侧字节测量（可选）

测量仅用于排查 TCP 上行是否通，判据 1 与判据 4 已覆盖同一信息，故非必需。需要时在 ydlidar
启动之前独占从端运行：

```bash
python3 - <<'EOF'
import os, time, tty, select
fd = os.open('/tmp/tty_laser', os.O_RDWR | os.O_NOCTTY)
tty.setraw(fd)                      # 等价于 stty raw: 关掉 ICANON/ECHO/ISIG
t0, n = time.time(), 0
while time.time() - t0 < 5:
    if select.select([fd], [], [], 0.5)[0]:
        n += len(os.read(fd, 4096))
dt = time.time() - t0
print(f"bytes={n}  window={dt:.1f}s  rate={n/dt:.0f} B/s")
EOF
```

判定只看量级：5 s 窗口读出 ≥1e4 字节（≥2000 B/s）即视为上行通畅。满速参考值 6888 B/s
（1.1），但窗口起点含一次 ESP32 重连（≤ `BRIDGE_RECONNECT_MS` 1000 ms，`BRIDGE_RECONNECT_MS`），
实测约为满速的一半，故不设精确期望值。

三条使用约束：

1. **必须独占从端，且早于 ydlidar** ：pty 从端是单一字节队列，多读者会瓜分同一字节流，脚本
   与 ydlidar 并存时两者都丢帧；脚本结束即关闭从端，连接随即回到不稳定状态（[06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1），属预期
   现象。
2. **必须置 raw 模式** ：从端默认处于规范模式（ICANON + ECHO + ISIG），二进制流被按行缓冲，
   0x03 等字节被解释为控制字符，直接 `cat` 会卡住或丢字节；脚本用 `tty.setraw()` 在同一 fd
   上完成，ydlidar 的串口层自行切 raw，驱动侧无需设置。
3. **重启 tcp_server 后必须重启 ydlidar** ：tcp_server 每次启动都重建 pty 并覆盖符号链接
   （`tcpserver.py:30-33`），`/dev/pts/N` 随之改变；ESP32 侧无需干预，固件按
   `BRIDGE_RECONNECT_MS`（`BRIDGE_RECONNECT_MS`，1000 ms）自动重连。

## 3. 结束与清理

- 停止顺序与启动顺序相反：终端 2 停 ydlidar（Ctrl-C）→ 终端 1 停 tcp_server
  （Ctrl-C）→ 下位机停串口监视器（Ctrl-C，板子可保持上电）。
- 停掉 ydlidar 之后、tcp_server 仍在运行的那段时间，从端已无读者，tcp_server 会立刻
  断开 ESP32 并反复打印「等待接受连接..／来自…的连接已建立」，下位机相应反复
  `[TCP] 已连接`。这是 [06_lidar_bridge.md](../design/06_lidar_bridge.md) 3.1 的直接结果，不是故障。
- tcp_server 退出后 `/tmp/tty_laser` 成为悬空符号链接（指向已关闭的 `/dev/pts/N`）。
  下次启动 tcp_server 会先删除再重建该链接（`tcpserver.py:31-33`），无需手工清理；
  但悬空期间不要启动 ydlidar，否则打不开设备。
- 独立透传验证通过后, 雷达链路在整机联调阶段由 bringup 一键入口接管, 下位机改烧主固件 (见 [main_firmware.md](main_firmware.md)); `stage04_lidar_bridge` 仅用于本次独立透传验证。
