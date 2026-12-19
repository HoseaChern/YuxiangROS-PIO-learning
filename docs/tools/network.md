# 网络配置与 micro-ROS 联调

本文只覆盖本项目主线所需的网络配置。固件网络参数位于 `include/RobotConfig/config.h`, 由 `config.example.h` 复制后本地修改。网络配置分为**首次构建**与**每次使用**两类: 首次构建创建 NetworkManager profile 与静态地址, 只在机器首次配置时执行; 每次使用前先确认 profile 已存在, 再拉起连接与启动 Agent。`nmcli connection add` 与热点创建命令会创建对象, 重复执行不会自动去重, 必须先用查询命令判断。

## 1. 通信通道与参数

| 通道 | 端口 | 协议 | 固件参数 | 上位机程序 |
| --- | --- | --- | --- | --- |
| micro-ROS XRCE | 8888 | UDP | `AGENT_IP_STR`, `AGENT_PORT` | `micro_ros_agent udp4 --port 8888` |
| 雷达透传 | 8889 | TCP | `AGENT_IP_STR`, `BRIDGE_TCP_PORT` | `ros_serial2wifi tcp_server` |

拓扑由 `WIFI_ROLE_AP` 选择, 两套地址与凭据在模板中按分支给出:

| 项 | 拓扑 A: 下位机 STA | 拓扑 B: 下位机 AP |
| --- | --- | --- |
| `WIFI_ROLE_AP` | `0` (默认) | `1` |
| 下位机角色 | 2.4G STA, 连入外部热点 | SoftAP, 地址 `192.168.4.1` |
| 上位机角色 | 电脑热点 (NetworkManager `shared`) | STA, 静态 IP 等于 `AGENT_IP_STR` |
| `AGENT_IP_STR` | 电脑热点网关地址 | 上位机静态地址 (模板值 `192.168.4.100`) |
| `WIFI_SSID`/`WIFI_PASS` | 电脑热点 SSID 与密码 | 不参与建网 |
| `WIFI_AP_SSID`/`WIFI_AP_PASS`/`WIFI_AP_CHANNEL` | 不参与建网 | 下位机 SoftAP 参数 |

约束:

- ESP32-S3 只支持 2.4 GHz, 热点必须使用 `band bg` 或关闭 5 GHz。
- 上位机当前 IP 必须等于 `config.h` 的 `AGENT_IP_STR`。
- `WIFI_SSID`/`WIFI_PASS` 必须为可写 `char[]`, 不能声明为 `constexpr`。
- 修改 `config.h` 后必须重新编译烧录对应固件。网络自举由 `include/NetBoot/net_boot.h` 的 `wifi_role_boot` 统一完成。

## 2. 拓扑 A: 电脑热点与固件 STA

固件侧设置 `WIFI_ROLE_AP=0`, `WIFI_SSID`/`WIFI_PASS` 与电脑热点一致, `AGENT_IP_STR` 为电脑热点网关地址。

### 2.1 首次构建 (仅一次)

```bash
# 1. 查询无线网卡名 (示例 wlp14s0)
nmcli device status

# 2. 确认网卡支持 AP 模式, 输出应包含 AP
iw list | sed -n '/Supported interface modes/,/^$/p'

# 3. 检查 Hotspot profile 是否已创建; 仅在不存在时创建
if ! nmcli -t -f NAME connection show | grep -qx 'Hotspot'; then
  nmcli device wifi hotspot ifname wlp14s0 con-name Hotspot \
    ssid '<SSID>' password '<PASSWORD>' band bg channel 6
else
  echo 'Hotspot profile already exists'
fi
```

### 2.2 每次使用

```bash
# 1. 确认 profile 已存在, 不存在则先执行 2.1
nmcli -t -f NAME connection show | grep -qx 'Hotspot' || {
  echo 'Hotspot profile missing: run section 2.1'; exit 1;
}

# 2. 拉起热点并核对网关地址与 config.h 的 AGENT_IP_STR 一致
nmcli connection up Hotspot
nmcli -f IP4.ADDRESS,IP4.GATEWAY device show wlp14s0
grep -n 'AGENT_IP_STR' include/RobotConfig/config.h

# 3. 确认 ROS 2 环境与 Agent 端口未被占用
source /opt/ros/jazzy/setup.bash
ss -lunp | grep ':8888' || \
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

固件侧首次按拓扑 A 编译烧录:

```bash
pio run -e stage02_ros_motion -t upload
pio device monitor -e stage02_ros_motion -b 115200
```

## 3. 拓扑 B: 固件 AP 与上位机 STA

固件侧在 `config.h` 设置 `WIFI_ROLE_AP=1` 并使用模板中的 `WIFI_AP_*` 与 AP 分支 `AGENT_IP_STR`。也可以通过编译宏覆盖:

```bash
PLATFORMIO_BUILD_FLAGS="-DWIFI_ROLE_AP=1" pio run -e stage02_ros_motion -t upload
```

### 3.1 首次构建 (仅一次)

```bash
# 1. 只在 profile 不存在时创建, 避免重复 profile
if ! nmcli -t -f NAME connection show | grep -qx 'AgentSTA'; then
  nmcli connection add type wifi ifname wlp14s0 con-name AgentSTA \
    autoconnect no ssid '<WIFI_AP_SSID>'
else
  echo 'AgentSTA profile already exists'
fi

# 2. 配置 WPA2 凭据与静态 IP (静态 IP 必须等于 config.h 的 AGENT_IP_STR)
nmcli connection modify AgentSTA wifi-sec.key-mgmt wpa-psk
nmcli connection modify AgentSTA wifi-sec.psk '<WIFI_AP_PASS>'
nmcli connection modify AgentSTA ipv4.method manual \
  ipv4.addresses '<AGENT_IP_STR>/24'
```

### 3.2 每次使用

```bash
# 1. 确认 profile 已存在, 不存在则先执行 3.1
nmcli -t -f NAME connection show | grep -qx 'AgentSTA' || {
  echo 'AgentSTA profile missing: run section 3.1'; exit 1;
}

# 2. 连入下位机热点并确认静态 IP 与 AGENT_IP_STR 一致
nmcli connection up AgentSTA
ip -4 addr show wlp14s0
ping -c 3 192.168.4.1

# 3. 启动 Agent
source /opt/ros/jazzy/setup.bash
ss -lunp | grep ':8888' || \
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

## 4. 网络就绪与话题验证

固件串口日志:

```text
[WiFi] connected, local IP=10.42.0.x
[micro_ros] node "fishbot_motion_control" ready, spinning
```

拓扑 B 对应日志为 `[WiFi] softAP "<ssid>" ready, IP=192.168.4.1`。节点名约定:

| 固件 | 节点名 |
| --- | --- |
| `stage02_ros_motion` | `fishbot_motion_control` |
| `stage03_balance_teleop`, 主固件 | `fishbot_balance` |

话题验证命令:

```bash
ros2 node list
ros2 topic info /cmd_vel -v
ros2 topic info /balance_enable -v
ros2 topic hz /odom

# 武装请求
ros2 topic pub --once /balance_enable std_msgs/msg/Bool "{data: true}"
```

固件在 Agent 未启动时按重建周期自动重试; Agent 后启动时无需复位固件。

## 5. 排障速查

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| 雷达搜不到 SSID | 热点运行在 5 GHz | 使用 `band bg` 或关闭 5 GHz |
| 无法获取 IP 或 ping 不通网关 | 网段不一致或客户端隔离 | 检查 `IP4.ADDRESS`; AP 模式检查上位机静态地址 |
| ping 通但 Agent 无会话 | `AGENT_IP_STR` 与本机 IP 不一致, 或 UDP 8888 被拦截 | 对齐 IP; 检查防火墙; 确认 8888 上 Agent 在运行 |
| 重复出现多个 Hotspot/AgentSTA profile | 首次构建命令被重复执行 | `nmcli -f NAME,TYPE connection show` 检查; `nmcli connection delete <多余 profile>` |
| 热点无法启动 | 网卡不支持 AP 角色 | `iw list` 检查; 更换网卡 |
| 固件先上电, Agent 后启动 | 固件处于重试周期 | 等待一个重连周期, 无需复位 |
| 两轮通信时断时续 | 2.4G 信道干扰 | 将热点信道改为 1/6/11 中较空闲者 |
| AP 模式周期性复位 | 早期版本 micro-ROS 生命周期问题 | 使用当前 `net_boot.h` 与统一重建循环固件 |
