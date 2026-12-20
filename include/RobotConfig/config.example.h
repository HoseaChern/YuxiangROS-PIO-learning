/**
 * @file config.example.h
 * @brief config.h 的入库占位镜像: 硬件接线、部署环境与通用参数
 *
 * 从属关系: 实际编译烧录以本地 config.h 为准; 本文件只保存可入库的占位值与同步后的
 * 通用结构。修改通用常量时先改 config.h, 再同步到本文件; 新机器可复制本文件为
 * config.h 后填入本机引脚、WiFi 凭据与标定参数。
 * config.h 已被 .gitignore 忽略, 本文件与 config.h 使用同一 include guard, 同一翻译单元内只应包含其一。
 *
 * 收纳范围 (src/fishbot_ctrl/、src/examples/ 与 src/stages/ 各固件共用):
 *   - 串口波特率与控制周期
 *   - 电机/编码器引脚
 *   - PID 与运动学标定参数
 *   - 默认目标速度与单位换算
 *   - WiFi 凭据与 micro-ROS Agent 网络配置 (SSID/密码/IP/端口)
 *   - micro-ROS 任务/发布/时间同步参数
 *   - 话题名与节点名
 *
 * 不收纳: EXECUTOR_HANDLES 等按各固件 micro-ROS 订阅/定时器数量取值的常量, 保留在各固件本地定义
 * (主固件=3, stage02_ros_motion=2, stage03_balance_teleop=2);
 * 平衡车固件 (主固件 / stage03_balance_teleop) 的节点名 BALANCE_NODE_NAME="fishbot_balance" 亦为本地定义,
 * 与本文件的 NODE_NAME (stage02_ros_motion 使用) 互相区分。
 */
#ifndef ROBOTCONFIG_H
#define ROBOTCONFIG_H

#include <cstdint> // uint8_t / uint16_t / uint32_t / int16_t

// ---- 串口参数 ----

constexpr uint32_t SERIAL_BAUD = 115200; // 串口波特率

// ---- 电机引脚 (电机0: 5/4, 电机1: 6/7) ----

constexpr uint8_t MOTOR_LEFT_PIN_A = 5;
constexpr uint8_t MOTOR_LEFT_PIN_B = 4;
constexpr uint8_t MOTOR_RIGHT_PIN_A = 6;
constexpr uint8_t MOTOR_RIGHT_PIN_B = 7;

// ---- 编码器引脚 (编码器0: 16/15, 编码器1: 17/18) ----

constexpr uint8_t ENC_LEFT_PIN_A = 16;
constexpr uint8_t ENC_LEFT_PIN_B = 15;
constexpr uint8_t ENC_RIGHT_PIN_A = 17;
constexpr uint8_t ENC_RIGHT_PIN_B = 18;

// ---- 串口在线自整定编译开关 ----
// 0 = 关闭 (默认生产固件); 1 = 开启有线 USB 串口在线整定服务
// 通常无需手改: esp32-s3-devkitc-1-tune 环境以 -DFISHBOT_AUTO_TUNE=1 注入
#ifndef FISHBOT_AUTO_TUNE
#define FISHBOT_AUTO_TUNE 0
#endif

// ---- PID 参数 ----

constexpr float PID_KP = 0.625f;           // 比例增益
constexpr float PID_KI = 0.125f;           // 积分增益
constexpr float PID_KD = 0.0f;             // 微分增益
constexpr float PID_OUTPUT_LIMIT = 100.0f; // 输出限幅 ±100

// ---- 运动学参数 ----

constexpr float WHEEL_DISTANCE_MM = 175.0f;        // 轮间距, 单位 mm
constexpr float DISTANCE_PER_TICK_MM = 0.1427138f; // 单个脉冲对应的轮子前进距离, 单位 mm

// ---- 默认目标速度 (无外部指令时的标定目标) ----

constexpr float TARGET_LINEAR_SPEED_MM_S = 50.0f;  // 目标线速度, 单位 mm/s
constexpr float TARGET_ANGULAR_SPEED_RAD_S = 0.1f; // 目标角速度, 单位 rad/s

// ---- 测试专用参数 ----

constexpr uint32_t STEP_DELAY_MS = 2000;    // stage01_motion_bringup: 每个方向保持时间, 单位 ms
constexpr int16_t MOTOR_SPEED = 70;         // stage01_motion_bringup: 测试转速, 范围 [-100, 100]
constexpr float TARGET_SPEED_MM_S = 100.0f; // stage01_motion_bringup: 目标轮速, 单位 mm/s

// ---- 单位换算 ----

constexpr float MPS_TO_MMPS = 1000.0f; // m/s -> mm/s
constexpr float MS_TO_S = 1000.0f;     // mm/ms -> mm/s
constexpr double S_TO_NS = 1e6;        // 秒 -> 纳秒 (时间戳换算)

// ---- 控制周期 ----

constexpr uint32_t LOOP_DELAY_MS = 10; // 主循环调度节拍, 单位 ms

// ---- 网络拓扑模式 ----

// 0 = 接入(STA)模式(默认): ESP32 作为 STA 连外部 AP(路由/手机热点/电脑热点), 沿用现有方式
// 1 = 自组网(AP)模式(试验): ESP32 自开 2.4G SoftAP, 上位机作为 STA 连入并配静态 IP
// 用 #ifndef 包裹以支持命令行 -DWIFI_ROLE_AP=1 覆盖, 便于不改本文件做 AP 试验
#ifndef WIFI_ROLE_AP
#define WIFI_ROLE_AP 0
#endif

// ---- 网络配置 ----

#if WIFI_ROLE_AP == 1
// AP 模式: agent 跑在上位机(STA 侧), 上位机须手动静态 IP 192.168.4.100
constexpr char AGENT_IP_STR[] = "192.168.4.100"; // 上位机静态 IP(运行 micro-ROS Agent 的电脑)
constexpr char WIFI_AP_SSID[] = "fishbot-ap";    // SoftAP 广播 SSID
constexpr char WIFI_AP_PASS[] = "fishbot123";    // WPA2 密码, >=8 位
constexpr uint8_t WIFI_AP_CHANNEL = 6;           // 2.4G 信道 1~13
#else
// STA 模式(默认): agent 跑在外部 AP 固定网关侧
constexpr char AGENT_IP_STR[] = "10.42.0.1"; // 主机 IP(运行 micro-ROS Agent 的电脑)
#endif
constexpr uint16_t AGENT_PORT = 8888; // Agent UDP 端口

// ---- WiFi 凭据 ----
// 注意: 凭据须为可写 char 数组, 因 set_microros_wifi_transports 接口要求 char*, 不能 constexpr

char WIFI_SSID[] = "YOUR_WIFI_SSID";
char WIFI_PASS[] = "YOUR_WIFI_PASSWORD";

// ---- 任务/发布/时间同步参数 ----

constexpr uint32_t MICRO_ROS_STACK_SIZE = 10240; // micro-ROS 任务栈字节数
constexpr uint8_t MICRO_ROS_TASK_PRIO = 1;       // 任务优先级
constexpr uint32_t TRANSPORT_SETUP_MS = 2000;    // 传输层设置等待时间, 单位 ms
// micro-ROS 会话重建间隔: agent 不可达/会话断开后延时重试, 单位 ms
constexpr uint32_t RECONNECT_INTERVAL_MS = 2000;
constexpr uint32_t ODOM_PUBLISH_MS = 50;   // 里程计发布周期, 单位 ms
constexpr uint32_t SYNC_ATTEMPT_MS = 1000; // 时间同步单次尝试时长, 单位 ms
constexpr uint32_t SYNC_POLL_MS = 10;      // 时间同步轮询间隔, 单位 ms

// ---- 雷达透传任务参数 (主环境融合固件: bridge_task) ----

constexpr uint32_t BRIDGE_STACK_SIZE = 8192; // bridge_task 任务栈字节数
constexpr uint8_t BRIDGE_TASK_PRIO = 1;      // bridge_task 任务优先级
// 任务核心号 0: 透传依赖 WiFi/TCP, 与网络协议栈同核可避免跨核调度开销
constexpr uint8_t BRIDGE_TASK_CORE = 0;

// ---- 话题与节点 ----

constexpr char CMD_VEL_TOPIC[] = "/cmd_vel"; // 速度指令话题名
// 节点名: stage02_ros_motion 用; 平衡车固件 (主固件 / stage03_balance_teleop) 本地定义 BALANCE_NODE_NAME
constexpr char NODE_NAME[] = "fishbot_motion_control";
constexpr char ODOM_TOPIC[] = "/odom"; // 里程计话题名

// ---- 激光雷达转接 (stage04_lidar_bridge / 主固件 bridge_task) ----
// X2L 接口 (MX1.25-4P, 线序从左到右 M_CTR->GND->Tx->VCC):
//   VCC(5V) -> 电源 5V; GND -> GND; Tx -> 本固件 UART RX; M_CTR -> PWM 调速
// 注意: X2L 无数据 RX 引脚, 数据仅从 Tx 出 (单通道)。

constexpr uint8_t LIDAR_UART_RX_PIN = 14; // 雷达 Tx -> ESP32 UART1 RX (普通 GPIO, 避开 strapping)
constexpr uint8_t LIDAR_MOTOR_CTRL_PIN = 13; // 雷达 M_CTR 电机调速 (LEDC PWM 输出)
constexpr uint32_t LIDAR_BAUD = 115200;      // 雷达串口波特率 (与上位机 ydlidar.yaml 一致)
constexpr uint32_t LIDAR_PWM_FREQ = 10000;   // M_CTR PWM 频率, 单位 Hz (X2L 手册规格典型值 10kHz)
constexpr uint8_t LIDAR_PWM_RES = 8;         // M_CTR PWM 分辨率, 单位 bit
constexpr uint8_t LIDAR_PWM_CHANNEL = 0;     // M_CTR LEDC 通道号 (stage04_lidar_bridge 独占, 取 0)
constexpr uint32_t LIDAR_MOTOR_SPEED =
    89; // M_CTR 初始占空比 35% (89/255, 对齐 X2L 手册 PWM 典型值)

constexpr uint16_t BRIDGE_TCP_PORT = 8889;     // 上位机 ros_serial2wifi tcp_server 端口
constexpr uint32_t BRIDGE_RECONNECT_MS = 1000; // TCP 断线重连间隔, 单位 ms

// ---- 直立环参数 (stage03_balance_teleop / 主固件) ----
// I2C 引脚从 N16R8 空闲集合 {3,46,9,10,11,12} 中选取:
// 避开 strapping 引脚 3/46, 取 9/10 (无其他复用冲突); MPU6050 模块板载上拉电阻

constexpr uint8_t IMU_SDA_PIN = 10;         // MPU6050 SDA
constexpr uint8_t IMU_SCL_PIN = 9;          // MPU6050 SCL
constexpr uint32_t IMU_FAIL_LOOP_MS = 1000; // IMU 探测失败死循环延时, 单位 ms (便于排查接线)

constexpr uint32_t BALANCE_PERIOD_MS = 5;     // 控制节拍, 单位 ms (200Hz, 三环统一节拍)
constexpr uint32_t BALANCE_STACK_SIZE = 4096; // balance_task 任务栈字节数
constexpr uint8_t BALANCE_TASK_PRIO = 5;      // 任务优先级 (硬实时控制, 高于网络类任务)
constexpr uint8_t BALANCE_TASK_CORE = 1;      // 任务核心号 (避开 core0 的 WiFi 协议栈抖动)
constexpr uint32_t BALANCE_PRINT_MS = 100; // 状态打印周期, 100ms = 10Hz; 打印判定见其使用处 if 判断

constexpr float UPRIGHT_KP = 17.5f * 0.75f;    // 直立环比例增益, 单位 PWM/deg, 震荡临界 17.5
constexpr float UPRIGHT_KI = 0.0f;             // 直立环积分增益 (占位)
constexpr float UPRIGHT_KD = 1.375f * 0.75f;   // 直立环微分增益, 单位 PWM/(deg/s), 震荡临界 1.375
constexpr float UPRIGHT_PWM_LIMIT = 100.0f;    // 直立环输出限幅, 占空比百分比语义为 0~100
constexpr float UPRIGHT_ZERO_PITCH_DEG = 0.0f; // 机械中值角, 实测车身静止站立的平均 pitch 后修正

constexpr float UPRIGHT_ARM_ANGLE_DEG = 8.0f;    // 起控阈值: |pitch| 小于该值才使能输出
constexpr float UPRIGHT_FALL_ANGLE_DEG = 45.0f;  // 倒地保护阈值: |pitch| 大于该值立即停机
constexpr uint32_t UPRIGHT_CALM_DELAY_MS = 2000; // 校准前静置时长, 单位 ms
// 中值标定采样周期数 (40 * 5ms = 0.2s, 'c' 在线标定均值)
constexpr uint16_t UPRIGHT_CALIB_CYCLES = 40;

constexpr uint32_t IDLE_LOOP_MS = 1000; // 主循环空转延时, 单位 ms (控制全在 balance_task)

// ---- 速度环参数 (stage03_balance_teleop / 主固件) ----
// 速度环为外环 (PI, 无 D), 输出为期望角度增量 (deg), 从 theta_0 减去后作为直立环目标:
// target_angle = theta_0 - speed_output, 对应 docs 3.3 串级公式 ③
// 注意: update_pwm_speed 输出经四舍五入取整为 int16_t, 分辨率 1deg, 整定时留意

constexpr float SPEED_KP = 0.05f;             // 速度环比例增益, 单位 deg/(mm/s)
constexpr float SPEED_KI = SPEED_KP * 0.005f; // 速度环积分增益, 经验上为 KP 的 1/200
constexpr float SPEED_KD = 0.0f;              // 速度环微分增益 (占位)
constexpr float SPEED_OUTPUT_LIMIT = 10.0f;   // 速度环输出限幅 (角度增量, deg), 防目标角过大失衡
constexpr float SPEED_SETPOINT_MM_S = 0.0f;   // 历史保留常量, 当前三环固件目标速度由 /cmd_vel 提供, 未使用
constexpr float SPEED_STEP_MM_S = 10.0f;      // 历史保留常量, 当前固件不提供串口步进调速, 未使用

// ---- 转向环参数 (stage03_balance_teleop / 主固件) ----
// 指令项增益(开环转角驱动), 单位 PWM/deg (0.5 起步: 低于此单步差速<死区, 轮子不转)
constexpr float TURN_KP = 1.0f;
constexpr float TURN_KI = 0.0f; // 积分增益 (占位)
constexpr float TURN_KD = 0.6f; // 阻尼项增益(角速度阻尼), 单位 PWM/(deg/s) (经验起点, 待实测整定)
constexpr float TURN_PWM_LIMIT = 60.0f;      // 转向环输出限幅 (差速量 Δ, PWM), 防 Δ 过大破坏平衡
constexpr float TURN_ANGLE_STEP_DEG = 30.0f; // 历史保留常量, 当前转向目标由 /cmd_vel 提供, 未使用

// ---- 无线操控参数 (stage03_balance_teleop / 主固件: micro-ROS 无线遥控) ----
// /cmd_vel 指令限幅: teleop_twist_keyboard 默认 linear.x=0.5 m/s、angular.z=1.0 rad/s,
// 平衡车本体调节能力有限, 固件侧限幅兜底; 上位机也可用 teleop 参数降速
// (例如 --ros-args -p linear.x:=0.2, 详细操作见 docs/design/05_teleop.md)

constexpr float CMD_MAX_LINEAR_MM_S = 300.0f;   // /cmd_vel linear.x 限幅, 单位 mm/s
constexpr float CMD_MAX_ANGULAR_DEG_S = 150.0f; // /cmd_vel angular.z 限幅, 单位 deg/s
// rad/s -> deg/s (偏航角速度换算, 避开 Arduino 宏 RAD_TO_DEG)
constexpr float RAD_S_TO_DEG_S = 57.2958f;
constexpr char BALANCE_ENABLE_TOPIC[] = "/balance_enable"; // 武装使能话题 (std_msgs/Bool)

#endif // ROBOTCONFIG_H
