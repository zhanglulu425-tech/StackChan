/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include "hal.h"
#include "servo_transition_gate.h"
#include "drivers/FTServo_Arduino/src/SCSCL.h"
#include <atomic>
#include <stackchan/stackchan.h>
#include <smooth_ui_toolkit.hpp>
#include <mooncake_log.h>
#include <settings.h>
#include <freertos/semphr.h>

using namespace smooth_ui_toolkit;
using namespace stackchan::motion;

static SCSCL _scs_bus;
static SemaphoreHandle_t _scs_bus_mutex = nullptr;
static std::atomic<stackchan::hal::ServoTransportState> _servo_transport_state{
    stackchan::hal::ServoTransportState::Native};
static bool _servo_transition_gate_ran = false;
static stackchan::hal::ServoTransitionGateResult _servo_transition_gate_cache;
static uint32_t _last_transport_block_log_tick = 0;

static bool _servo_transport_allows_motion()
{
    return stackchan::hal::servoTransportAllowsMotion(_servo_transport_state.load());
}

static void _log_transport_blocked_once()
{
    const uint32_t now = GetHAL().millis();
    if (now - _last_transport_block_log_tick >= 1000) {
        _last_transport_block_log_tick = now;
        mclog::tagWarn("HAL-Servo-Gate", "servo bus operation blocked: transport unavailable");
    }
}

class ScsBusLockGuard {
public:
    ScsBusLockGuard()
    {
        configASSERT(_scs_bus_mutex != nullptr);
        xSemaphoreTake(_scs_bus_mutex, portMAX_DELAY);
    }

    ~ScsBusLockGuard()
    {
        xSemaphoreGive(_scs_bus_mutex);
    }
};

struct ServoConfig_t {
    int id             = -1;
    int defaultZeroPos = 0;
    Vector2i angleLimit;
    Vector2i rawPosLimit;
    std::string settingNs;
    std::string settingZeroPositionKey;
    bool enablePwmMode = false;
    bool enableStallProtection = false;
};

class ScsServo : public Servo {
public:
    static inline const std::string _tag = "ScsServo";

    ScsServo(const ServoConfig_t& config) : _config(config), _runtime_raw_pos_limit(config.rawPosLimit)
    {
    }

    void init() override
    {
        reset_runtime_limits();
        set_angle_limit(_config.angleLimit);
        get_zero_pos_from_nvs();
        Servo::init();
    }

    void get_zero_pos_from_nvs()
    {
        _zero_pos     = _config.defaultZeroPos;
        bool is_valid = false;

        {
            Settings settings(_config.settingNs, false);
            int nvs_zero_pos = settings.GetInt(_config.settingZeroPositionKey, -1);

            // Limit check
            if (nvs_zero_pos >= _config.rawPosLimit.x && nvs_zero_pos <= _config.rawPosLimit.y) {
                _zero_pos = nvs_zero_pos;
                is_valid  = true;
                mclog::tagInfo(_tag, "id: {} get zero pos: {} from settings", _config.id, _zero_pos);
            } else {
                is_valid = false;
                mclog::tagWarn(_tag, "id: {} get invalid zero pos: {} from settings", _config.id, nvs_zero_pos);
            }
        }

        if (!is_valid) {
            _zero_pos = _config.defaultZeroPos;
            mclog::tagInfo(_tag, "id: {} override zero pos to default: {}", _config.id, _zero_pos);

            Settings settings(_config.settingNs, true);
            settings.SetInt(_config.settingZeroPositionKey, _zero_pos);
        }
    }

    void set_angle_impl(int angle) override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            _log_transport_blocked_once();
            return;
        }

        int mapped_angle = _zero_pos + angle * 16 / 5 / 10;  // 一步对应 0.3125度, 0.3125 = 5/16
        mapped_angle     = uitk::clamp(mapped_angle, _runtime_raw_pos_limit.x, _runtime_raw_pos_limit.y);

        // mclog::tagInfo(_tag, "id: {} mapped angle: {}", _id, mapped_angle);

        if (update_stall_protection(mapped_angle)) {
            return;
        }

        check_mode(Mode::Position);
        int write_ack = _scs_bus.WritePos(_config.id, mapped_angle, 20, 0);
        if (write_ack != 1 && GetHAL().millis() - _last_write_failure_log_tick >= 1000) {
            _last_write_failure_log_tick = GetHAL().millis();
            mclog::tagWarn(_tag, "id: {} position write not acknowledged: {}", _config.id, write_ack);
        }
    }

    int getCurrentAngle() override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            _last_position_feedback_valid = false;
            return uitk::clamp(Servo::getCurrentAngle(), getAngleLimit().x, getAngleLimit().y);
        }

        int current_pos = _scs_bus.ReadPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            _last_position_feedback_valid = false;
            int fallback_angle = uitk::clamp(Servo::getCurrentAngle(), getAngleLimit().x, getAngleLimit().y);
            mclog::tagWarn(_tag, "id: {} ignore invalid current pos: {}, fallback angle: {}", _config.id, current_pos,
                           fallback_angle);
            return fallback_angle;
        }

        _last_position_feedback_valid = true;
        int angle = raw_pos_to_angle(current_pos);
        angle     = uitk::clamp(angle, getAngleLimit().x, getAngleLimit().y);
        // mclog::tagInfo(_tag, "id: {} current pos: {} angle: {}", _id, current_pos, angle);
        return angle;
    }

    bool hasValidPositionFeedback() const override
    {
        return _servo_transport_allows_motion() && _last_position_feedback_valid;
    }

    bool is_moving_impl() override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            return false;
        }
        int moving = _scs_bus.ReadMove(_config.id);
        // mclog::tagInfo(_tag, "id: {} moving: {}", _id, moving);
        return moving != 0;
    }

    void setTorqueEnabled(bool enabled) override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            if (enabled) {
                _log_transport_blocked_once();
            }
            return;
        }
        Servo::setTorqueEnabled(enabled);
        int write_ack = _scs_bus.EnableTorque(_config.id, enabled ? 1 : 0);
        if (write_ack != 1) {
            mclog::tagWarn(_tag, "id: {} torque write not acknowledged: {}", _config.id, write_ack);
        }
        // mclog::tagInfo(_tag, "id: {} set torque: {}", _id, enabled);
    }

    bool getTorqueEnabled() override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            return false;
        }
        int torque_enable = _scs_bus.ReadToqueEnable(_config.id);
        // mclog::tagInfo(_tag, "id: {} torque enable: {}", _id, torque_enable);
        return torque_enable > 0;
    }

    void setCurrentAngleAsZero() override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            _log_transport_blocked_once();
            return;
        }
        int current_pos = _scs_bus.ReadPos(_config.id);
        if (!is_raw_pos_valid(current_pos)) {
            mclog::tagWarn(_tag, "id: {} ignore invalid zero calibration pos: {}, keep zero pos: {}", _config.id,
                           current_pos, _zero_pos);
            return;
        }

        _zero_pos = current_pos;
        reset_runtime_limits();

        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void resetZeroCalibration() override
    {
        _zero_pos = _config.defaultZeroPos;
        reset_runtime_limits();

        Settings settings(_config.settingNs, true);
        settings.SetInt(_config.settingZeroPositionKey, _zero_pos);

        mclog::tagInfo(_tag, "id: {} set zero pos: {} to settings", _config.id, _zero_pos);
    }

    void rotate(int velocity) override
    {
        ScsBusLockGuard lock;
        if (!_servo_transport_allows_motion()) {
            _log_transport_blocked_once();
            return;
        }
        velocity = uitk::clamp(velocity, -1000, 1000);

        if (!_config.enablePwmMode) {
            return;
        }

        int mapped_velocity = map_range(velocity, 0, 1000, 0, 1023);

        check_mode(Mode::PWM);
        _scs_bus.WritePWM(_config.id, mapped_velocity);
    }

private:
    enum class Mode { Position = 0, PWM = 1 };

    ServoConfig_t _config;
    Vector2i _runtime_raw_pos_limit;
    int _zero_pos      = 0;
    Mode _current_mode = Mode::Position;

    static constexpr uint32_t kStallFeedbackIntervalMs = 50;
    static constexpr int kStallMinTargetDeltaRaw       = 8;
    static constexpr int kStallMaxPositionDeltaRaw     = 1;
    static constexpr int kStallCurrentRiseThreshold    = 80;
    static constexpr int kStallLoadRiseThreshold       = 150;
    static constexpr int kStallCurrentAbsThreshold     = 350;
    static constexpr int kStallLoadAbsThreshold        = 650;
    static constexpr int kStallConfirmSamples          = 2;

    uint32_t _last_stall_check_tick = 0;
    int _last_stall_raw_pos         = 0;
    int _last_stall_current_abs     = 0;
    int _last_stall_load_abs        = 0;
    int _last_stall_direction       = 0;
    int _stall_confirm_count        = 0;
    bool _last_stall_feedback_valid = false;
    bool _last_position_feedback_valid = false;
    uint32_t _last_write_failure_log_tick = 0;

    static int abs_int(int value)
    {
        return value < 0 ? -value : value;
    }

    bool is_raw_pos_valid(int raw_pos) const
    {
        return raw_pos >= _config.rawPosLimit.x && raw_pos <= _config.rawPosLimit.y;
    }

    int raw_pos_to_angle(int raw_pos) const
    {
        return (raw_pos - _zero_pos) * 5 * 10 / 16;
    }

    void reset_runtime_limits()
    {
        _runtime_raw_pos_limit = _config.rawPosLimit;
        set_angle_limit(_config.angleLimit);
        reset_stall_detection();
    }

    void reset_stall_detection()
    {
        _last_stall_feedback_valid = false;
        _last_stall_direction      = 0;
        _stall_confirm_count       = 0;
    }

    bool update_stall_protection(int target_raw_pos)
    {
        if (!_config.enableStallProtection) {
            return false;
        }

        const uint32_t now = GetHAL().millis();
        if (now - _last_stall_check_tick < kStallFeedbackIntervalMs) {
            return false;
        }
        _last_stall_check_tick = now;

        if (_scs_bus.FeedBack(_config.id) < 0) {
            reset_stall_detection();
            return false;
        }

        const int current_raw_pos = _scs_bus.ReadPos(-1);
        const int current_abs     = abs_int(_scs_bus.ReadCurrent(-1));
        const int load_abs        = abs_int(_scs_bus.ReadLoad(-1));

        if (!is_raw_pos_valid(current_raw_pos)) {
            reset_stall_detection();
            return false;
        }

        const int target_delta = target_raw_pos - current_raw_pos;
        if (abs_int(target_delta) < kStallMinTargetDeltaRaw) {
            reset_stall_detection();
            return false;
        }

        const int direction = target_delta > 0 ? 1 : -1;
        if (_last_stall_feedback_valid && direction == _last_stall_direction) {
            const int pos_delta = abs_int(current_raw_pos - _last_stall_raw_pos);
            const bool position_stuck = pos_delta <= kStallMaxPositionDeltaRaw;
            const bool current_spike  = current_abs >= kStallCurrentAbsThreshold ||
                                       current_abs - _last_stall_current_abs >= kStallCurrentRiseThreshold;
            const bool load_spike = load_abs >= kStallLoadAbsThreshold ||
                                    load_abs - _last_stall_load_abs >= kStallLoadRiseThreshold;

            if (position_stuck && (current_spike || load_spike)) {
                _stall_confirm_count++;
            } else if (pos_delta > kStallMaxPositionDeltaRaw) {
                _stall_confirm_count = 0; 
            }
        } else {
            _stall_confirm_count = 0;
        }

        _last_stall_raw_pos         = current_raw_pos;
        _last_stall_current_abs     = current_abs;
        _last_stall_load_abs        = load_abs;
        _last_stall_direction       = direction;
        _last_stall_feedback_valid = true;

        if (_stall_confirm_count < kStallConfirmSamples) {
            return false;
        }

        handle_stall(current_raw_pos, direction, current_abs, load_abs);
        return true;
    }

    void handle_stall(int raw_pos, int direction, int current_abs, int load_abs)
    {
        int angle = raw_pos_to_angle(raw_pos);
        angle     = uitk::clamp(angle, _config.angleLimit.x, _config.angleLimit.y);

        auto angle_limit = getAngleLimit();
        if (direction > 0) {
            if (raw_pos < _runtime_raw_pos_limit.y) {
                _runtime_raw_pos_limit.y = raw_pos;
            }
            if (angle < angle_limit.y) {
                angle_limit.y = angle;
            }
        } else {
            if (raw_pos > _runtime_raw_pos_limit.x) {
                _runtime_raw_pos_limit.x = raw_pos;
            }
            if (angle > angle_limit.x) {
                angle_limit.x = angle;
            }
        }
        set_angle_limit(angle_limit);
        stop_motion_at_angle(angle);
        reset_stall_detection();

        check_mode(Mode::Position);
        _scs_bus.WritePos(_config.id, raw_pos, 20, 0);

        mclog::tagWarn(_tag,
                       "id: {} stall detected, raw: {}, angle: {}, dir: {}, current: {}, load: {}, limit: [{}, {}]",
                       _config.id, raw_pos, angle, direction, current_abs, load_abs, angle_limit.x, angle_limit.y);
    }

    void check_mode(Mode targetMode)
    {
        if (targetMode == _current_mode) {
            return;
        }

        _scs_bus.SwitchMode(_config.id, static_cast<uint8_t>(targetMode));
        _current_mode = targetMode;
    }
};

class ServoTransitionOps {
public:
    void enterChecking()
    {
        ScsBusLockGuard lock;
        _servo_transport_state.store(stackchan::hal::ServoTransportState::Checking);
    }

    void publishState(stackchan::hal::ServoTransportState state)
    {
        ScsBusLockGuard lock;
        _servo_transport_state.store(state);
    }

    void powerHigh()
    {
        auto before = GetHAL().getServoPowerHint();
        GetHAL().setServoPowerEnabled(true);
        auto after = GetHAL().getServoPowerHint();
        mclog::tagInfo("HAL-Servo-Gate",
                       "power_hint: expander_present={} latch_before={} input_before={} latch_after={} input_after={} "
                       "(non-authoritative)",
                       before.expanderPresent, before.outputLatchHigh, before.inputLevelHigh, after.outputLatchHigh,
                       after.inputLevelHigh);
    }

    void delayMs(int ms)
    {
        GetHAL().delay(static_cast<uint32_t>(ms));
    }

    int ping(int id)
    {
        ScsBusLockGuard lock;
        const int result = _scs_bus.Ping(static_cast<uint8_t>(id));
        const int error  = static_cast<int>(_scs_bus.getLastError());
        mclog::tagInfo("HAL-Servo-Gate", "ping: id={} result={} error={}", id, result, error);
        return result;
    }

    bool restartUart()
    {
        ScsBusLockGuard lock;
        _scs_bus.end();
        GetHAL().delay(20);
        const bool started = _scs_bus.begin(UART_NUM_1, 1000000, 6, 7);
        _scs_bus.IOTimeOut = 30;
        mclog::tagInfo("HAL-Servo-Gate", "uart_restart: started={} timeout_ms={}", started,
                       _scs_bus.IOTimeOut);
        return started;
    }
};

static const char* _servo_transport_state_name(stackchan::hal::ServoTransportState state)
{
    switch (state) {
        case stackchan::hal::ServoTransportState::Native:
            return "native";
        case stackchan::hal::ServoTransportState::Checking:
            return "checking";
        case stackchan::hal::ServoTransportState::ReadyInitial:
            return "ready_initial";
        case stackchan::hal::ServoTransportState::ReadyRecovered:
            return "ready_recovered";
        case stackchan::hal::ServoTransportState::Unavailable:
            return "unavailable";
    }
    return "unknown";
}

void Hal::recordServoTransportState(const char* phase)
{
    ServoTransitionOps ops;
    const auto power = getServoPowerHint();
    const int yaw    = ops.ping(1);
    const int pitch  = ops.ping(2);
    mclog::tagInfo(
        "HAL-Servo-Gate",
        "probe: phase={} expander_present={} power_latch_hint={} power_input_hint={} yaw={} pitch={} "
        "(power hints are non-authoritative)",
        phase, power.expanderPresent, power.outputLatchHigh, power.inputLevelHigh, yaw, pitch);
}

bool Hal::validateServoTransportAfterXiaozhiInit()
{
    if (_servo_transition_gate_ran) {
        return stackchan::hal::servoTransportIsReady(_servo_transport_state.load());
    }

    ServoTransitionOps ops;
    auto result = stackchan::hal::runServoTransitionGate(
        ops, _servo_transition_gate_ran, _servo_transition_gate_cache);

    const auto power = getServoPowerHint();
    mclog::tagInfo(
        "HAL-Servo-Gate",
        "result: state={} initial=[{},{}] uart_attempted={} uart_restarted={} recovered=[{},{}] "
        "expander_present={} power_latch_hint={} power_input_hint={} (power hints are non-authoritative)",
        _servo_transport_state_name(result.state), result.initial.yawPing, result.initial.pitchPing,
        result.uartRestartAttempted, result.uartRestarted, result.recovered.yawPing, result.recovered.pitchPing,
        power.expanderPresent, power.outputLatchHigh, power.inputLevelHigh);

    if (!stackchan::hal::servoTransportIsReady(result.state)) {
        mclog::tagError("HAL-Servo-Gate", "AI servo transport unavailable; motion is fail-closed until reboot");
        return false;
    }
    return true;
}

bool Hal::isServoTransportAdmitted() const
{
    return stackchan::hal::servoTransportIsReady(_servo_transport_state.load());
}

void Hal::servo_init()
{
    mclog::tagInfo("HAL-Servo", "init");

    _scs_bus_mutex = xSemaphoreCreateMutex();
    configASSERT(_scs_bus_mutex != nullptr);
    if (!_scs_bus.begin(UART_NUM_1, 1000000, 6, 7)) {
        mclog::tagError("HAL-Servo", "failed to initialize SCS bus");
    }

    ServoConfig_t yaw_servo_config;
    yaw_servo_config.id                     = 1;
    yaw_servo_config.defaultZeroPos         = 460;
    yaw_servo_config.angleLimit             = Vector2i(-1280, 1280);
    yaw_servo_config.rawPosLimit            = Vector2i(0, 1000);
    yaw_servo_config.settingNs              = "servo";
    yaw_servo_config.settingZeroPositionKey = "zero_pos_1";
    yaw_servo_config.enablePwmMode          = true;

    ServoConfig_t pitch_servo_config;
    pitch_servo_config.id                     = 2;
    pitch_servo_config.defaultZeroPos         = 620;
    pitch_servo_config.angleLimit             = Vector2i(30, 870);
    pitch_servo_config.rawPosLimit            = Vector2i(0, 1000);
    pitch_servo_config.settingNs              = "servo";
    pitch_servo_config.settingZeroPositionKey = "zero_pos_2";
    pitch_servo_config.enableStallProtection  = true;

    auto yaw_servo   = std::make_unique<ScsServo>(yaw_servo_config);
    auto pitch_servo = std::make_unique<ScsServo>(pitch_servo_config);
    auto motion      = std::make_unique<Motion>(std::move(yaw_servo), std::move(pitch_servo));
    motion->init();

    GetStackChan().attachMotion(std::move(motion));
}
