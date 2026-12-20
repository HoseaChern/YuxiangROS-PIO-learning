# AutoTuneSerial 库

主线固件可选的有线串口整定服务端。库只负责 ASCII 行协议解析、参数名转发、遥测发送与链路看门狗, 不包含 PID 公式、本车参数名或上位机优化算法。

## 1. 模型与接口

- `AutoTuneTarget`: 固件适配窄接口, 提供参数枚举、按名读写、空闲状态、武装/指令请求、观测快照与手动字符转发。
- `AutoTuneSample`: 控制任务发布的单拍观测快照, 字段与协议 `@T` 帧一致。
- `AutoTuneSerialServer`: 创建 core0 低优先级任务, 独占串口接收; 以 `@` 开头的帧按协议处理, 其它字符 `s`/`c` 转发为手动命令。

协议、安全边界与并发约束见 [docs/design/08_auto_tuning.md](../../docs/design/08_auto_tuning.md); 上位机见 [tuning/README.md](../../tuning/README.md)。

## 2. 用法

```cpp
#include <AutoTuneSerial.h>

AutoTuneSerialServer server;

void setup() {
    // ...初始化串口、控制对象与任务...
    server.begin(&target, &Serial, BALANCE_PERIOD_MS);
}
```

`begin` 需要目标适配器实现完整 `AutoTuneTarget`。发送缓冲不足时库丢弃当前遥测帧而不阻塞服务循环, 从而保证 `@ARM,1` 后的 1000 ms 链路看门狗可执行 disarm 与指令清零。
