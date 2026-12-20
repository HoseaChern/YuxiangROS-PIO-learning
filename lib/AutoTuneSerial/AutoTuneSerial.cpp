#include "AutoTuneSerial.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

constexpr uint8_t AutoTuneSerialServer::kProtocolVersion;
constexpr size_t AutoTuneSerialServer::kMaxFrameLength;
constexpr uint32_t AutoTuneSerialServer::kLinkTimeoutMs;
constexpr uint32_t AutoTuneSerialServer::kTaskStackSize;
constexpr uint8_t AutoTuneSerialServer::kTaskPriority;
constexpr uint8_t AutoTuneSerialServer::kTaskCore;
constexpr uint32_t AutoTuneSerialServer::kMaxStreamDivider;
constexpr float AutoTuneSerialServer::kMaxLinearMps;
constexpr float AutoTuneSerialServer::kMaxAngularRps;

namespace {

bool parseFloat(const char* token, float* value) {
    if ((token == nullptr) || (*token == '\0')) {
        return false;
    }
    char* end = nullptr;
    const float parsed = std::strtof(token, &end);
    if ((end == token) || (*end != '\0') || !std::isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

bool parseUnsigned(const char* token, uint32_t* value) {
    if ((token == nullptr) || (*token == '\0')) {
        return false;
    }
    for (const char* p = token; *p != '\0'; ++p) {
        if ((*p < '0') || (*p > '9')) {
            return false;
        }
    }
    char* end = nullptr;
    const unsigned long parsed = std::strtoul(token, &end, 10);
    if ((end == token) || (*end != '\0')) {
        return false;
    }
    *value = static_cast<uint32_t>(parsed);
    return true;
}

bool noMoreTokens(char** save) { return strtok_r(nullptr, ",", save) == nullptr; }

} // namespace

bool AutoTuneSerialServer::begin(
    AutoTuneTarget* target, HardwareSerial* serial, uint32_t control_period_ms
) {
    if ((target == nullptr) || (serial == nullptr) || (control_period_ms == 0)) {
        return false;
    }
    target_ = target;
    serial_ = serial;
    control_period_ms_ = control_period_ms;
    const BaseType_t created = xTaskCreatePinnedToCore(
        taskEntry,
        "auto_tune",
        kTaskStackSize,
        this,
        kTaskPriority,
        nullptr,
        kTaskCore
    );
    if (created != pdPASS) {
        serial_->println("[AT] serial auto-tune task creation failed");
        return false;
    }
    serial_->printf("[AT] serial auto-tune server ready, protocol=%u\n", kProtocolVersion);
    return true;
}

void AutoTuneSerialServer::taskEntry(void* context) {
    static_cast<AutoTuneSerialServer*>(context)->run();
}

void AutoTuneSerialServer::run() {
    for (;;) {
        while (serial_->available() > 0) {
            handleByte(static_cast<char>(serial_->read()));
        }

        const uint32_t now = millis();
        if (watchdog_active_ && ((now - last_rx_ms_) >= kLinkTimeoutMs)) {
            target_->requestCommand(0.0f, 0.0f);
            target_->requestArm(false);
            watchdog_active_ = false;
            writeError("LINK_TIMEOUT", "host heartbeat lost, disarm and zero command");
        }

        if ((stream_divider_ > 0) && (static_cast<int32_t>(now - next_sample_ms_) >= 0)) {
            emitSample();
            const uint32_t period_ms = stream_divider_ * control_period_ms_;
            next_sample_ms_ += period_ms;
            if (static_cast<int32_t>(now - next_sample_ms_) >= 0) {
                next_sample_ms_ = now + period_ms;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void AutoTuneSerialServer::handleByte(char ch) {
    if (ch == '\n') {
        if (receiving_ && !overflow_) {
            rx_buffer_[rx_length_] = '\0';
            handleFrame(rx_buffer_);
        }
        receiving_ = false;
        overflow_ = false;
        rx_length_ = 0;
        return;
    }
    if (ch == '\r') {
        return;
    }
    if (!receiving_) {
        if (ch == '@') {
            receiving_ = true;
            overflow_ = false;
            rx_length_ = 0;
            rx_buffer_[rx_length_++] = ch;
        } else if ((ch == 's') || (ch == 'c')) {
            target_->onManualCommand(ch);
        }
        return;
    }
    if (rx_length_ >= kMaxFrameLength) {
        overflow_ = true;
        return;
    }
    rx_buffer_[rx_length_++] = ch;
}

void AutoTuneSerialServer::handleFrame(char* line) {
    last_rx_ms_ = millis();

    char* save = nullptr;
    char* command = strtok_r(line, ",", &save);
    if (command == nullptr) {
        writeError("BAD_CMD", "empty frame");
        return;
    }

    if (std::strcmp(command, "@PING") == 0) {
        if (!noMoreTokens(&save)) {
            writeError("BAD_ARG", "PING takes no argument");
            return;
        }
        serial_->printf("@PONG,%lu\n", static_cast<unsigned long>(last_rx_ms_));
        return;
    }

    if (std::strcmp(command, "@INFO") == 0) {
        if (!noMoreTokens(&save)) {
            writeError("BAD_ARG", "INFO takes no argument");
            return;
        }
        // 固定缓冲整帧一次写入, 避免多段 printf 被其它任务日志插入
        char frame[kMaxFrameLength + 1];
        int length = std::snprintf(frame, sizeof(frame), "@INFO,%u", kProtocolVersion);
        const size_t count = target_->parameterCount();
        for (size_t i = 0;
             (i < count) && (length > 0) && (length < static_cast<int>(sizeof(frame)));
             ++i) {
            const int remaining = static_cast<int>(sizeof(frame)) - length;
            const int written =
                std::snprintf(frame + length, remaining, ",%s", target_->parameterName(i));
            if (written < 0 || written >= remaining) {
                length = -1;
                break;
            }
            length += written;
        }
        if (length > 0 && length < static_cast<int>(sizeof(frame))) {
            frame[length++] = '\n';
            serial_->write(reinterpret_cast<const uint8_t*>(frame), static_cast<size_t>(length));
        } else {
            writeError("BAD_ARG", "INFO frame too long");
        }
        return;
    }

    if (std::strcmp(command, "@GET") == 0) {
        char* name = strtok_r(nullptr, ",", &save);
        if ((name == nullptr) || !noMoreTokens(&save)) {
            writeError("BAD_ARG", "GET requires one parameter name");
            return;
        }
        float value = 0.0f;
        if (!target_->getParameter(name, &value)) {
            writeError("UNKNOWN_PARAM", name);
            return;
        }
        serial_->printf("@VAL,%s,%.7g\n", name, value);
        return;
    }

    if (std::strcmp(command, "@SET") == 0) {
        char* name = strtok_r(nullptr, ",", &save);
        char* raw_value = strtok_r(nullptr, ",", &save);
        float value = 0.0f;
        if ((name == nullptr) || (raw_value == nullptr) || !noMoreTokens(&save) ||
            !parseFloat(raw_value, &value)) {
            writeError("BAD_ARG", "SET requires name,value");
            return;
        }
        if (!target_->isIdle()) {
            writeError("BUSY", "SET is only allowed while idle");
            return;
        }
        const char* error = nullptr;
        if (!target_->setParameter(name, value, &error)) {
            writeError((error != nullptr) ? error : "SET_FAILED", name);
            return;
        }
        writeOk("SET");
        return;
    }

    if (std::strcmp(command, "@ARM") == 0) {
        char* raw_armed = strtok_r(nullptr, ",", &save);
        uint32_t armed = 0;
        if ((raw_armed == nullptr) || !noMoreTokens(&save) || !parseUnsigned(raw_armed, &armed) ||
            (armed > 1)) {
            writeError("BAD_ARG", "ARM requires 0 or 1");
            return;
        }
        if ((armed == 1) && !target_->isIdle()) {
            writeError("BUSY", "already running");
            return;
        }
        target_->requestArm(armed == 1);
        watchdog_active_ = (armed == 1);
        last_rx_ms_ = millis();
        writeOk("ARM");
        return;
    }

    if (std::strcmp(command, "@CMD") == 0) {
        char* raw_linear = strtok_r(nullptr, ",", &save);
        char* raw_angular = strtok_r(nullptr, ",", &save);
        float linear_mps = 0.0f;
        float angular_rps = 0.0f;
        if ((raw_linear == nullptr) || (raw_angular == nullptr) || !noMoreTokens(&save) ||
            !parseFloat(raw_linear, &linear_mps) || !parseFloat(raw_angular, &angular_rps)) {
            writeError("BAD_ARG", "CMD requires linear_mps,angular_rps");
            return;
        }
        if ((std::fabs(linear_mps) > kMaxLinearMps) || (std::fabs(angular_rps) > kMaxAngularRps)) {
            writeError("RANGE", "command exceeds firmware limit");
            return;
        }
        target_->requestCommand(linear_mps, angular_rps);
        writeOk("CMD");
        return;
    }

    if (std::strcmp(command, "@STREAM") == 0) {
        char* raw_divider = strtok_r(nullptr, ",", &save);
        uint32_t divider = 0;
        if ((raw_divider == nullptr) || !noMoreTokens(&save) ||
            !parseUnsigned(raw_divider, &divider) || (divider > kMaxStreamDivider)) {
            writeError("BAD_ARG", "STREAM requires divider in [0,10]");
            return;
        }
        stream_divider_ = divider;
        if (divider > 0) {
            next_sample_ms_ = millis() + (divider * control_period_ms_);
        }
        writeOk("STREAM");
        return;
    }

    if (std::strcmp(command, "@STOP") == 0) {
        if (!noMoreTokens(&save)) {
            writeError("BAD_ARG", "STOP takes no argument");
            return;
        }
        stream_divider_ = 0;
        target_->requestCommand(0.0f, 0.0f);
        target_->requestArm(false);
        watchdog_active_ = false;
        writeOk("STOP");
        return;
    }

    writeError("BAD_CMD", "unknown command");
}

void AutoTuneSerialServer::emitSample() {
    const uint32_t sequence = telemetry_seq_++;
    // 发送缓冲 (ESP32 UART FIFO 128 B) 放不下整帧时丢弃本拍, 避免阻塞服务循环而延误看门狗;
    // 序号仍递增, 上位机可由序号缺口识别丢帧.
    if (serial_->availableForWrite() < static_cast<int>(kMaxFrameLength + 8)) {
        return;
    }
    AutoTuneSample sample;
    target_->readSample(&sample);
    // 固定缓冲 + 一次 write, 服务任务不进行堆分配
    char frame[kMaxFrameLength + 1];
    const int length = std::snprintf(
        frame,
        sizeof(frame),
        "@T,%lu,%lu,%u,%.2f,%.2f,%.2f,%.2f,%d,%d,%.1f,%.1f\n",
        static_cast<unsigned long>(sequence),
        static_cast<unsigned long>(sample.timestamp_ms),
        static_cast<unsigned>(sample.state),
        sample.theta_deg,
        sample.omega_pitch_dps,
        sample.omega_z_dps,
        sample.speed_mm_s,
        sample.pwm_left,
        sample.pwm_right,
        sample.reference_speed_mm_s,
        sample.reference_omega_z_dps
    );
    if (length > 0 && length < static_cast<int>(sizeof(frame))) {
        serial_->write(reinterpret_cast<const uint8_t*>(frame), static_cast<size_t>(length));
    }
}

void AutoTuneSerialServer::writeOk(const char* what) { serial_->printf("@OK,%s\n", what); }

void AutoTuneSerialServer::writeError(const char* code, const char* detail) {
    serial_->printf("@ERR,%s,%s\n", code, detail);
}
