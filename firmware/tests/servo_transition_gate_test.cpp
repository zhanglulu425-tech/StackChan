/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#include <hal/servo_transition_gate.h>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace {

using stackchan::hal::ServoTransitionGateResult;
using stackchan::hal::ServoTransportState;
using stackchan::hal::runServoTransitionGate;
using stackchan::hal::servoTransportAllowsMotion;
using stackchan::hal::servoTransportIsReady;

void expect(bool condition, const char* label)
{
    if (!condition) {
        std::cerr << "failed: " << label << '\n';
        std::exit(1);
    }
}

struct FakeOps {
    std::vector<int> pingResults;
    std::vector<std::string> trace;
    bool restartResult = true;
    size_t pingIndex    = 0;

    void enterChecking()
    {
        trace.emplace_back("enter_checking");
    }

    void publishState(ServoTransportState state)
    {
        switch (state) {
            case ServoTransportState::ReadyInitial:
                trace.emplace_back("publish_ready_initial");
                break;
            case ServoTransportState::ReadyRecovered:
                trace.emplace_back("publish_ready_recovered");
                break;
            case ServoTransportState::Unavailable:
                trace.emplace_back("publish_unavailable");
                break;
            default:
                expect(false, "only terminal states are published");
        }
    }

    void powerHigh()
    {
        trace.emplace_back("power_high");
    }

    void delayMs(int ms)
    {
        trace.emplace_back("delay_" + std::to_string(ms));
    }

    int ping(int id)
    {
        trace.emplace_back("ping_" + std::to_string(id));
        expect(pingIndex < pingResults.size(), "ping result available");
        return pingResults[pingIndex++];
    }

    bool restartUart()
    {
        trace.emplace_back("uart_restart");
        return restartResult;
    }
};

ServoTransitionGateResult run(FakeOps& ops, bool& hasRun, ServoTransitionGateResult& cache)
{
    return runServoTransitionGate(ops, hasRun, cache);
}

void testReadyInitialAndCached()
{
    FakeOps ops{{1, 2}};
    bool hasRun = false;
    ServoTransitionGateResult cache;

    auto first = run(ops, hasRun, cache);
    expect(first.state == ServoTransportState::ReadyInitial, "initial ready state");
    expect(first.initial.ready(), "initial ready probe");
    expect(!first.uartRestartAttempted, "no restart when ready");
    expect(ops.trace.front() == "enter_checking", "checking boundary is first");
    expect(ops.trace.back() == "publish_ready_initial", "initial result published last");
    const auto traceSize = ops.trace.size();

    auto second = run(ops, hasRun, cache);
    expect(second.state == ServoTransportState::ReadyInitial, "cached state");
    expect(ops.trace.size() == traceSize, "cached run performs no operations");
}

void testReadyAfterOneRestart()
{
    FakeOps ops{{-1, -1, 1, 2}};
    bool hasRun = false;
    ServoTransitionGateResult cache;
    auto result = run(ops, hasRun, cache);

    expect(result.state == ServoTransportState::ReadyRecovered, "recovered ready state");
    expect(result.uartRestartAttempted && result.uartRestarted, "one successful restart");
    expect(result.recovered.ready(), "recovered probe ready");
    expect(ops.trace == std::vector<std::string>({"enter_checking", "power_high", "delay_200", "ping_1",
                                                  "ping_2", "uart_restart", "power_high", "delay_200",
                                                  "ping_1", "ping_2", "publish_ready_recovered"}),
           "bounded recovery sequence");
}

void testRestartFailureStops()
{
    FakeOps ops{{-1, -1}};
    ops.restartResult = false;
    bool hasRun = false;
    ServoTransitionGateResult cache;
    auto result = run(ops, hasRun, cache);

    expect(result.state == ServoTransportState::Unavailable, "restart failure unavailable");
    expect(result.uartRestartAttempted && !result.uartRestarted, "restart failure recorded");
    expect(ops.pingIndex == 2, "no ping after failed restart");
    expect(ops.trace.back() == "publish_unavailable", "restart failure published unavailable");
}

void testPartialRecoveryFailsClosed()
{
    FakeOps ops{{-1, 2, 1, -1}};
    bool hasRun = false;
    ServoTransitionGateResult cache;
    auto result = run(ops, hasRun, cache);

    expect(result.state == ServoTransportState::Unavailable, "partial recovery unavailable");
    expect(!result.recovered.ready(), "partial recovery not ready");
    expect(ops.trace.back() == "publish_unavailable", "partial recovery published unavailable");
}

void testBothStillMissingFailsClosed()
{
    FakeOps ops{{-1, -1, -1, -1}};
    bool hasRun = false;
    ServoTransitionGateResult cache;
    auto result = run(ops, hasRun, cache);

    expect(result.state == ServoTransportState::Unavailable, "missing servos unavailable");
    expect(ops.pingIndex == 4, "exactly four bounded pings");

    const auto traceSize = ops.trace.size();
    auto cached = run(ops, hasRun, cache);
    expect(cached.state == ServoTransportState::Unavailable, "unavailable result cached");
    expect(ops.trace.size() == traceSize, "unavailable cache prevents repeated recovery");
}

void testMotionAdmission()
{
    expect(servoTransportAllowsMotion(ServoTransportState::Native), "native motion allowed");
    expect(!servoTransportAllowsMotion(ServoTransportState::Checking), "checking motion blocked");
    expect(servoTransportAllowsMotion(ServoTransportState::ReadyInitial), "initial ready motion allowed");
    expect(servoTransportAllowsMotion(ServoTransportState::ReadyRecovered), "recovered motion allowed");
    expect(!servoTransportAllowsMotion(ServoTransportState::Unavailable), "unavailable motion blocked");
    expect(servoTransportIsReady(ServoTransportState::ReadyInitial), "initial ready is transport ready");
    expect(servoTransportIsReady(ServoTransportState::ReadyRecovered), "recovered is transport ready");
    expect(!servoTransportIsReady(ServoTransportState::Native), "native is not admitted to AI");
}

}  // namespace

int main()
{
    testReadyInitialAndCached();
    testReadyAfterOneRestart();
    testRestartFailureStops();
    testPartialRecoveryFailsClosed();
    testBothStillMissingFailsClosed();
    testMotionAdmission();
    return 0;
}
