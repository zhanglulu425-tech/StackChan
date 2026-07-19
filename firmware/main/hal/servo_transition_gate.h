/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#pragma once

namespace stackchan::hal {

enum class ServoTransportState {
    Native,
    Checking,
    ReadyInitial,
    ReadyRecovered,
    Unavailable,
};

struct ServoTransportProbe {
    int yawPing   = -1;
    int pitchPing = -1;

    bool ready() const
    {
        return yawPing == 1 && pitchPing == 2;
    }
};

struct ServoTransitionGateResult {
    ServoTransportState state = ServoTransportState::Native;
    ServoTransportProbe initial;
    ServoTransportProbe recovered;
    bool uartRestartAttempted = false;
    bool uartRestarted        = false;
};

inline bool servoTransportAllowsMotion(ServoTransportState state)
{
    return state == ServoTransportState::Native || state == ServoTransportState::ReadyInitial ||
           state == ServoTransportState::ReadyRecovered;
}

inline bool servoTransportIsReady(ServoTransportState state)
{
    return state == ServoTransportState::ReadyInitial || state == ServoTransportState::ReadyRecovered;
}

template <typename Ops>
ServoTransitionGateResult runServoTransitionGate(Ops& ops, bool& hasRun, ServoTransitionGateResult& cached)
{
    if (hasRun) {
        return cached;
    }
    hasRun      = true;
    cached      = {};
    cached.state = ServoTransportState::Checking;
    ops.enterChecking();

    auto finish = [&](ServoTransportState state) {
        cached.state = state;
        ops.publishState(state);
        return cached;
    };

    // Reassert the existing enable level only.  Never power-cycle the servos.
    ops.powerHigh();
    ops.delayMs(200);
    cached.initial = ServoTransportProbe{ops.ping(1), ops.ping(2)};
    if (cached.initial.ready()) {
        return finish(ServoTransportState::ReadyInitial);
    }

    cached.uartRestartAttempted = true;
    cached.uartRestarted        = ops.restartUart();
    if (!cached.uartRestarted) {
        return finish(ServoTransportState::Unavailable);
    }

    ops.powerHigh();
    ops.delayMs(200);
    cached.recovered = ServoTransportProbe{ops.ping(1), ops.ping(2)};
    return finish(cached.recovered.ready() ? ServoTransportState::ReadyRecovered
                                           : ServoTransportState::Unavailable);
}

}  // namespace stackchan::hal
