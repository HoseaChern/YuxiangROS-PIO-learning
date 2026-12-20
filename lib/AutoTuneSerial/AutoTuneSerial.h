#ifndef AUTOTUNE_SERIAL_H
#define AUTOTUNE_SERIAL_H

#include <Arduino.h>

#include <cstddef>
#include <cstdint>

/**
 * @brief 控制任务发布给串口服务任务的单拍观测快照.
 *
 * 字段语义见 docs/design/08_auto_tuning.md 第 4 节; theta_deg 为相对机械中值的倾角误差.
 */
struct AutoTuneSample {
    uint32_t timestamp_ms = 0;
    uint8_t state = 0; // 0=kIdle, 1=kRunning
    float theta_deg = 0.0f;
    float omega_pitch_dps = 0.0f;
    float omega_z_dps = 0.0f;
    float speed_mm_s = 0.0f;
    int16_t pwm_left = 0;
    int16_t pwm_right = 0;
    float reference_speed_mm_s = 0.0f;
    float reference_omega_z_dps = 0.0f;
};

/**
 * @brief 被控固件向串口协议服务提供的窄接口.
 *
 * 服务端只通过参数名读写数值, 不包含任何 PID 或控制律知识; 固件适配层实现本接口后,
 * 控制任务与协议任务之间仅共享参数快照、命令回调和观测快照.
 */
class AutoTuneTarget {
  public:
    virtual ~AutoTuneTarget() = default;

    virtual size_t parameterCount() const = 0;
    virtual const char* parameterName(size_t index) const = 0;
    virtual bool setParameter(const char* name, float value, const char** error) = 0;
    virtual bool getParameter(const char* name, float* value) = 0;

    virtual bool isIdle() = 0;
    virtual void requestArm(bool armed) = 0;
    virtual void requestCommand(float linear_mps, float angular_rps) = 0;
    virtual void readSample(AutoTuneSample* sample) = 0;
    virtual void onManualCommand(char command) = 0;
};

/**
 * @brief 有线 USB 串口在线整定服务端.
 *
 * 协议为 ASCII 行协议, 一行一条消息, 详见 docs/design/08_auto_tuning.md 第 4 节.
 * 服务任务位于 core0 低优先级, 不参与 5 ms 控制节拍; 链路超时后自动解除武装并清零指令.
 */
class AutoTuneSerialServer {
  public:
    static constexpr uint8_t kProtocolVersion = 1;

    bool begin(AutoTuneTarget* target, HardwareSerial* serial, uint32_t control_period_ms);

  private:
    static void taskEntry(void* context);
    void run();
    void handleByte(char ch);
    void handleFrame(char* line);
    void emitSample();
    void writeOk(const char* what);
    void writeError(const char* code, const char* detail);

    static constexpr size_t kMaxFrameLength = 96;
    static constexpr uint32_t kLinkTimeoutMs = 1000;
    static constexpr uint32_t kTaskStackSize = 6144;
    static constexpr uint8_t kTaskPriority = 1;
    static constexpr uint8_t kTaskCore = 0;
    static constexpr uint32_t kMaxStreamDivider = 10;
    static constexpr float kMaxLinearMps = 0.3f;
    static constexpr float kMaxAngularRps = 2.61799f;

    AutoTuneTarget* target_ = nullptr;
    HardwareSerial* serial_ = nullptr;
    uint32_t control_period_ms_ = 5;
    char rx_buffer_[kMaxFrameLength + 1] = {};
    size_t rx_length_ = 0;
    bool receiving_ = false;
    bool overflow_ = false;
    uint32_t telemetry_seq_ = 0;
    uint32_t stream_divider_ = 0;
    uint32_t next_sample_ms_ = 0;
    uint32_t last_rx_ms_ = 0;
    bool watchdog_active_ = false;
};

#endif // AUTOTUNE_SERIAL_H
