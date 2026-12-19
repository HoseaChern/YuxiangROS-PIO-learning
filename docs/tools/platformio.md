# PlatformIO 使用说明

本文只记录本仓库主线开发需要的 PlatformIO 操作。主线环境为 ESP32-S3-DevKitC-1、Arduino framework; 主机单元测试环境为 PlatformIO `native`。

## 1. 工程结构

- `platformio.ini`: 主固件、示例、阶段固件与测试环境配置。公共 ESP32 配置集中在 `[esp32_common]`, 各环境用 `extends = esp32_common` 继承。
- `src/fishbot_ctrl/`: 主固件。
- `src/examples/`: 参考书示例。
- `src/stages/`: 阶段固件。
- `lib/`: 算法库与本地化第三方库。
- `test/`: 主机单元测试独立工程, 自带 `test/platformio.ini`。

同一时间只允许一个目录的 `setup()/loop()` 参与编译, 因此每个 ESP32 环境使用 `build_src_filter` 只正向包含自己的源码目录:

```ini
[env:esp32-s3-devkitc-1]
extends = esp32_common
build_src_filter = +<fishbot_ctrl>

[env:stage02_ros_motion]
extends = esp32_common
build_src_filter = +<stages/stage02_ros_motion>
```

`build_src_filter` 会整体替换默认规则, 因此只写正向包含即可。该选项为环境级配置; `src_dir` 只能配置在 `[platformio]` 全局段, 不能写在环境段。

## 2. 编译、烧录与监视

```bash
# 主固件
pio run -e esp32-s3-devkitc-1
pio run -e esp32-s3-devkitc-1 -t upload
pio device monitor -e esp32-s3-devkitc-1 -b 115200

# 示例或阶段固件: 用环境名选择
pio run -e example01_helloworld
pio run -e stage01_motion_bringup -t upload
pio device monitor -e stage01_motion_bringup -b 115200

# 列出全部环境
pio project config --json-output
```

`monitor_speed` 未在配置中设置, 串口监视必须显式传入 `-b 115200`, 与固件 `SERIAL_BAUD` 一致。

## 3. 主机单元测试

主机测试使用独立工程目录 `test/`, 不扫描主工程 `lib/` 中的 ESP32 第三方库:

```bash
pio test -d test -e native
pio test -d test -e native -f test_pid
pio test -d test -e native -f test_kinematics
```

测试工程配置位于 `test/platformio.ini`, 通过 `lib_deps = file://../lib/Kinematics` 与 `file://../lib/PIDController` 引入纯算法库。

## 4. 编译数据库与 clangd

`compile_commands.json` 为生成物, 不入库。刷新流程:

```bash
mkdir -p .pio/ccdbs
for env in esp32-s3-devkitc-1 example01_helloworld example02_LED \
           example03_Ultrasound example04_IMU \
           stage01_motion_bringup stage02_ros_motion \
           stage03_balance_teleop stage04_lidar_bridge; do
  pio run -e "$env" -t compiledb
  cp compile_commands.json ".pio/ccdbs/$env.json"
done

python3 tools/merge_ccdb.py
```

`tools/merge_ccdb.py` 只合并 `platformio.ini` 中的 ESP32 环境, 补齐 `include/` 纯头文件目录与 xtensa 工具链 `-isystem` 路径, 并为主源文件缺失的头文件生成解析条目。删除旧环境后, 对应的 `.pio/ccdbs/<env>.json` 不再被读取。

VS Code 的 `.vscode/settings.json` 为 clangd 配置了 `--query-driver=**/xtensa-esp32s3-elf-*`, 用于解析 xtensa 工具链头文件。更新编译数据库后执行 `clangd: Restart language server`。

## 5. 清理与诊断

```bash
# 清理主工程当前环境产物
pio run -e esp32-s3-devkitc-1 -t clean

# 清理全部构建产物 (保留平台工具与包)
rm -rf .pio/build .pio/ccdbs compile_commands.json

# 清理 clangd 索引缓存
rm -rf .cache/clangd

# 查看工具链与包版本
pio --version
pio pkg list
pio system info
```

## 6. 常见问题

| 现象 | 原因 | 处理 |
| --- | --- | --- |
| `Unknown board ID` 或 `src_dir` 被忽略 | `src_dir` 写入环境段 | 改用环境级 `build_src_filter`, 全局路径配置写在 `[platformio]` |
| 多个 `setup`/`loop` 重定义 | 环境未筛选源码目录 | 检查该环境的 `build_src_filter` 只包含目标目录 |
| micro-ROS 环境链接失败 | 公共段 `lib_ignore` 仍忽略 `micro_ros_platformio` | 该环境设置 `lib_ignore =` 并保留 `board_microros_transport = wifi` |
| 非 micro-ROS 环境构建触发 micro-ROS 钩子 | 未保持公共段默认忽略 | 确认环境继承 `[esp32_common]` 且不覆盖 `lib_ignore` |
| 串口监视乱码 | 默认波特率 9600 | 添加 `-b 115200` |
| clangd 报头文件或基础类型未知 | 编译数据库过期 | 按第 4 节重新生成并合并, 重启 clangd |
| 上传串口占用或找不到设备 | 监视器占用端口或 udev 权限 | 关闭监视器; 检查 `pio device list` 与串口权限 |
