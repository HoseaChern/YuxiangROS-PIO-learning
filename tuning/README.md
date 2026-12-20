# 有线串口在线增益整定

本目录是主固件 `src/fishbot_ctrl` 的上位机整定工具。PC 通过 USB Type-C 连接 ESP32-S3 的调试串口, 以 ASCII 行协议读写运行期参数、武装、下发指令并采集 100 Hz 遥测; 固件服务端位于 `lib/AutoTuneSerial`, 仅在调参环境 `esp32-s3-devkitc-1-tune` 编入。模型、代价与协议见 [docs/design/08_auto_tuning.md](../docs/design/08_auto_tuning.md)。

手动整定流程 [docs/reproduction/tuning.md](../docs/reproduction/tuning.md) 仍是安全基线。自动整定只改 RAM 参数, 断电恢复 `config.h`; 整定结果由工具打印为 C++ 常量, 人工粘贴到 `include/RobotConfig/config.h` 并重新编译生产固件。

## 1. 原理与边界

固件只暴露六个标量参数名与一条遥测帧, 不包含代价函数或搜索算法; 上位机只实现协议、标称化代价、试次执行与坐标模式搜索, 不复制三环控制律。有效自由变量为 `upright_kp`、`upright_kd`、`speed_kp`、`speed_ki`、`turn_kd`; `turn_kp` 在转向折算中抵消, 保持基线正值。

整定按手动顺序分三阶段隔离: 直立环置零速度/转向环, 速度环置零转向环, 转向环固定前两阶段结果与 `turn_kp`。每阶段在对数空间按配置边界尝试候选, 直接以真实试次代价比较; 倒地、倾角超过 20 deg、起控超时或链路异常时立即停止并回滚基线。

## 2. 环境与依赖

在仓库根目录执行, 需要 Python 3.12 与 `pyserial`:

```bash
python -m pip install pyserial pytest
```

## 3. 固件编译与烧录

生产主固件不包含整定服务, 行为与性能不变:

```bash
pio run -e esp32-s3-devkitc-1 -t upload
```

整定固件与生产主固件同源, 仅增加 `-DFISHBOT_AUTO_TUNE=1`:

```bash
pio run -e esp32-s3-devkitc-1-tune -t upload
```

烧录后用 USB 线连接 PC 与 ESP32-S3 的 Type-C 调试口。若板卡为原生 USB CDC, 设备通常为 `/dev/ttyACM0`; 若经板载 USB-UART 桥接, 设备通常为 `/dev/ttyUSB0`。整定期间不依赖 WiFi 或 micro-ROS Agent, 启动日志中的网络重试不影响串口协议。

## 4. 设备检查与遥测

```bash
# 列出串口
python -m tuning ports

# 握手并读取六个参数
python -m tuning info --port /dev/ttyACM0

# 读取 5 s 遥测 (divider=2 对应 100 Hz, divider=4 对应 50 Hz)
python -m tuning monitor --port /dev/ttyACM0 --seconds 5 --divider 2
```

`info` 返回协议版本 1 与 `upright_kp`、`upright_kd`、`speed_kp`、`speed_ki`、`turn_kp`、`turn_kd` 当前运行期值。`monitor` 只采集遥测, 不武装、不下发指令。手动字符 `s` 与 `c` 在整定固件中仍可使用。

## 5. 整定步骤

1. 将小车可靠支撑或手扶, 周围留出净空, 保证 USB 线不卷入车轮; 确认 `config.h` 基线增益能让小车直立, 并完成机械中值标定。
2. 先做预演, 只读取设备参数并检查配置与边界:

   ```bash
   python -m tuning tune --port /dev/ttyACM0
   ```

3. 确认预演输出后执行真实试次, 全程有人值守:

   ```bash
   python -m tuning tune --port /dev/ttyACM0 --execute
   ```

   预演通过后工具依次执行 `upright`、`speed`、`turn` 三个阶段。每个候选前写入参数, 武装并等待进入 `kRunning`, 零指令预稳后执行指令时间表; 遥测采集结束、倒地或触发倾角中止时立即清零指令、解除武装并等待 `kIdle`。倒地会终止本次整定并自动把设备参数恢复为基线。

4. 正常结束后工具把最优参数留在设备 RAM 中供小范围人工复测, 并打印 `config.h` 常量片段。若希望结束后立即恢复基线, 添加 `--restore-baseline`。整定日志位于 `tuning_runs/<时间戳>/`:
   - `trials.jsonl`: 每次试次的阶段、候选参数、指标与全部遥测样本, 失败试次保留;
   - `summary.json`: 基线、最优与应用参数、各阶段结果; 失败时含错误原因。

5. 人工确认最优参数在手动整定流程下可重复后, 将常量片段写入 `include/RobotConfig/config.h`, 重新编译并烧录生产固件:

   ```bash
   pio run -e esp32-s3-devkitc-1 -t upload
   ```

## 6. 配置项

默认配置为 `configs/tuning/balance_online.toml`, 定义:

- 遥测分频 `telemetry_divider` 与心跳周期 `heartbeat_ms`; 心跳必须小于固件 1000 ms 看门狗。
- 安全阈值 `settle_s`、`arm_timeout_s`、`tilt_abort_deg`。
- 代价容差与 `fall_penalty`; 倒地得分必大于任何稳定试次。
- 各阶段搜索参数、固件侧隔离参数 `inactive`、盒约束 `bounds`、指令时间表 `waypoints` 与搜索步长。

自定义整定使用独立 TOML:

```bash
python -m tuning tune --port /dev/ttyACM0 --profile my_profile.toml
```

降低单次试次时长或最大轮数可在调试时使用 `--max-rounds 1` 与 `--out /tmp/fishbot_tune`。新增可调参数时, 在固件 `TUNE_PARAMS` 增加名称、字段指针与安全边界, 在 TOML 中引用同名参数; 优化器与协议无需修改。

## 7. 自检

```bash
cd tuning
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH=.. pytest -q
ruff check .
ruff format --check .
```

单元测试不连接真实串口, 覆盖协议编解码、会话请求、标称化代价、倒地得分单调性、配置校验、搜索与试次安全收尾。整定后的实车验证步骤仍按 [docs/reproduction/tuning.md](../docs/reproduction/tuning.md) 执行。
