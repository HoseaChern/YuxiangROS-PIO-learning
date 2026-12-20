# 文档索引

## 阅读路径

1. 先读仓库根目录 [README.md](../README.md), 了解定位、仓库地图与最短自检。
2. 需要理解控制模型与公式时读 [design/index.md](design/index.md) 及各专题文档。
3. 需要在新机器上部署、构建、联调时读 [reproduction/index.md](reproduction/index.md)。
4. 需要整定 PID 参数时读 [tuning.md](reproduction/tuning.md); 需要有线串口在线整定时读 [08_auto_tuning.md](design/08_auto_tuning.md) 与 [tuning/README.md](../tuning/README.md)。
5. 遇到构建、串口、网络或雷达故障时读 [troubleshooting.md](troubleshooting.md)。
6. 库的接口与配置在各自目录维护: [include/RobotConfig/README.md](../include/RobotConfig/README.md)、
   [lib/Kinematics/README.md](../lib/Kinematics/README.md)、
   [lib/PIDController/README.md](../lib/PIDController/README.md)。

## 主线文档

| 文档 | 职责 |
| --- | --- |
| [design/index.md](design/index.md) | 系统目标与控制链、已知限制、专题索引 |
| `design/01~08_*.md` | 按系统层次编号的专题: 公式推导、变量定义、模型假设、算法映射与设计依据; 08 为有线串口在线整定设计 |
| [reproduction/index.md](reproduction/index.md) | 环境、配置、构建烧录、阶段接口、雷达透传步骤、建图导航命令 |
| [tuning.md](reproduction/tuning.md) | 各环调参顺序、观测现象、判据与安全提示 |
| [troubleshooting.md](troubleshooting.md) | 故障现象、诊断路径、控制排障记录与处理 |
| [references.md](references.md) | 原书、器件手册与库来源 |

## 工具与环境文档 (docs/tools/)

以下文档只保留固件主线所需的平台操作与网络配置, 不属于控制设计主线:

| 文档 | 职责 |
| --- | --- |
| [tools/platformio.md](tools/platformio.md) | 工程结构、构建烧录、主机测试与编译数据库 |
| [tools/network.md](tools/network.md) | 网络拓扑、`nmcli`/Agent 配置、联调验证与排障 |

## 约定

- 实际编译配置以 `include/RobotConfig/config.h` 为主, `config.example.h` 是随其结构同步的入库镜像; 文档引用参数名, 不重复写具体引脚数值。
- 数值与判据只在其所属主题文档维护一处, 其他文档用链接引用。
- 源码中的阶段增量注释与 `reproduction/index.md` 第 3 节的环境表对应。
