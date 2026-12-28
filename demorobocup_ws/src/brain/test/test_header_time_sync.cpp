#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <thread>
#include <vector>

#include "goalkeeper/prediction.h"
#include "utils/header_time_sync.h"

namespace {

constexpr int64_t kMs = 1'000'000LL;
constexpr int64_t kSec = 1'000'000'000LL;
constexpr double kEps = 1e-3;

std::pair<int32_t, uint32_t> splitNs(int64_t ns)
{
    const int32_t sec = static_cast<int32_t>(ns / kSec);
    const uint32_t nsec = static_cast<uint32_t>(ns % kSec);
    return {sec, nsec};
}

void testNormalAndDelayedHeadersRealMode()
{
    brain_time::HeaderTimeSync sync;
    const int64_t baseRos = 1'798'420'000LL * kSec;
    const int64_t baseSteady = 100LL * kSec;

    // Seed steady-vs-wall clock relationship.
    sync.observeClocks(baseRos, baseSteady, false);

    // 1. Normal latency: 20 ms
    {
        const int64_t rosNow = baseRos + 100 * kMs;
        const int64_t steadyNow = baseSteady + 100 * kMs;
        const auto [s, ns] = splitNs(rosNow - 20 * kMs);
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::Ok);
        assert(r.timePoint.get_clock_type() == RCL_STEADY_TIME);
        assert(std::abs(r.ageMs - 20.0) < kEps);
        assert(r.timePoint.nanoseconds() == steadyNow - 20 * kMs);
    }

    // 2. Exact boundary delays: 499 ms, 500 ms, 501 ms, 1000 ms (clocks advance normally!)
    //    NONE of these may be clamped to steadyNow (0 ms).
    for (int64_t delayMs : {499LL, 500LL, 501LL, 1000LL}) {
        const int64_t step = 2000 * kMs + delayMs * kMs;
        const int64_t rosNow = baseRos + step;
        const int64_t steadyNow = baseSteady + step;
        const auto [s, ns] = splitNs(rosNow - delayMs * kMs);
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::Ok);
        assert(std::abs(r.ageMs - static_cast<double>(delayMs)) < kEps);
        assert(r.timePoint.nanoseconds() == steadyNow - delayMs * kMs);

        // Goalkeeper freshness gate (600 ms): 499/500/501 ms pass; 1000 ms is rejected!
        const rclcpp::Time nowSteady(steadyNow, RCL_STEADY_TIME);
        const bool gkFresh = brain_time::isObservationFreshAndOrdered(
            r.timePoint, rclcpp::Time(0, 0, RCL_STEADY_TIME), nowSteady, 600.0);
        assert(gkFresh == (delayMs <= 600));
        // Striker memory gate (3000 ms): all four (including 1000 ms) remain valid!
        const bool strikerFresh = brain_time::isObservationFreshAndOrdered(
            r.timePoint, rclcpp::Time(0, 0, RCL_STEADY_TIME), nowSteady, 3000.0);
        assert(strikerFresh);
    }
}

void testEmptyNegativeAndFutureHeaders()
{
    brain_time::HeaderTimeSync sync;
    const int64_t rosNow = 1'798'420'000LL * kSec;
    const int64_t steadyNow = 200LL * kSec;
    sync.observeClocks(rosNow, steadyNow, false);

    // Empty header (0, 0) -> invalid, never steadyNow
    {
        const auto r = sync.convert(0, 0, rosNow + 10 * kMs, steadyNow + 10 * kMs, false);
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::EmptyOrInvalidHeader);
        assert(r.timePoint.nanoseconds() == 0);
    }

    // Negative header -> invalid
    {
        const auto r = sync.convert(-5, 0, rosNow + 20 * kMs, steadyNow + 20 * kMs, false);
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::EmptyOrInvalidHeader);
        assert(r.timePoint.nanoseconds() == 0);
    }

    // Future header (+200 ms > 50 ms skew) -> rejected, never clamped to fresh steadyNow
    {
        const auto [s, ns] = splitNs(rosNow + 230 * kMs);
        const auto r = sync.convert(s, ns, rosNow + 30 * kMs, steadyNow + 30 * kMs, false);
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::FutureHeader);
        assert(r.timePoint.nanoseconds() == 0);
    }

    // Tiny cross-process skew (+10 ms <= 50 ms) -> accepted at steadyNow (age 0 ms)
    {
        const auto [s, ns] = splitNs(rosNow + 50 * kMs);
        const auto r = sync.convert(s, ns, rosNow + 40 * kMs, steadyNow + 40 * kMs, false);
        assert(r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::Ok);
        assert(std::abs(r.ageMs) < kEps);
    }
}

void testOutOfOrderAndExpiredDoNotCorruptTrajectory()
{
    brain_time::HeaderTimeSync sync;
    const int64_t baseRos = 1'798'420'000LL * kSec;
    const int64_t baseSteady = 300LL * kSec;
    sync.observeClocks(baseRos, baseSteady, false);

    goalkeeper::ImmBallTracker tracker;
    goalkeeper::ImmFilterConfig immCfg{};
    goalkeeper::PredictionConfig pcfg{};
    pcfg.blockLineX = -6.53;
    pcfg.goalHalfWidth = 1.30;
    pcfg.goalMargin = 0.15;
    pcfg.minSamples = 3;
    pcfg.minSpanSec = 0.06;

    rclcpp::Time lastAccepted{0, 0, RCL_STEADY_TIME};
    // Feed 5 fresh observations of a fast shot toward goal
    for (int i = 0; i < 5; ++i) {
        const int64_t dt = i * 50 * kMs;
        const int64_t rosNow = baseRos + dt + 20 * kMs;
        const int64_t steadyNow = baseSteady + dt + 20 * kMs;
        const auto [s, ns] = splitNs(baseRos + dt);
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        const rclcpp::Time nowSteady(steadyNow, RCL_STEADY_TIME);
        assert(brain_time::isObservationFreshAndOrdered(r.timePoint, lastAccepted, nowSteady, 600.0));
        lastAccepted = r.timePoint;
        const double x = -2.0 - 4.0 * (i * 0.05);
        tracker.update(r.timePoint.seconds(), x, 0.2, std::hypot(x + 6.53, 0.2), false, immCfg);
    }
    const auto predBefore = tracker.predictTrajectory(pcfg, immCfg);
    assert(predBefore.valid && predBefore.threatensGoal);

    // Out-of-order delayed message (150 ms older than lastAccepted, still within 600 ms):
    // converter preserves its true timestamp, and ordering gate rejects it without resetting tracker!
    {
        const int64_t rosNow = baseRos + 260 * kMs;
        const int64_t steadyNow = baseSteady + 260 * kMs;
        const auto [s, ns] = splitNs(baseRos + 50 * kMs); // older than 200 ms!
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        assert(std::abs(r.ageMs - 210.0) < kEps);
        const rclcpp::Time nowSteady(steadyNow, RCL_STEADY_TIME);
        assert(!brain_time::isObservationFreshAndOrdered(r.timePoint, lastAccepted, nowSteady, 600.0));
    }

    // Expired detection (1000 ms late) -> rejected by freshness gate!
    {
        const int64_t rosNow = baseRos + 1500 * kMs;
        const int64_t steadyNow = baseSteady + 1500 * kMs;
        const auto [s, ns] = splitNs(rosNow - 1000 * kMs);
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        assert(std::abs(r.ageMs - 1000.0) < kEps);
        const rclcpp::Time nowSteady(steadyNow, RCL_STEADY_TIME);
        assert(!brain_time::isObservationFreshAndOrdered(r.timePoint, lastAccepted, nowSteady, 600.0));
    }

    // Subsequent valid fresh observation resumes processing cleanly!
    {
        const int64_t rosNow = baseRos + 1550 * kMs;
        const int64_t steadyNow = baseSteady + 1550 * kMs;
        const auto [s, ns] = splitNs(rosNow - 15 * kMs);
        const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
        assert(r.valid);
        assert(std::abs(r.ageMs - 15.0) < kEps);
        const rclcpp::Time nowSteady(steadyNow, RCL_STEADY_TIME);
        assert(brain_time::isObservationFreshAndOrdered(r.timePoint, lastAccepted, nowSteady, 600.0));
    }
}

void testPositiveAndNegativeWallClockJumpsAndRecovery()
{
    brain_time::HeaderTimeSync sync;
    const int64_t baseRos = 1'798'420'000LL * kSec;
    const int64_t baseSteady = 400LL * kSec;

    // Stable baseline
    sync.observeClocks(baseRos, baseSteady, false);
    sync.observeClocks(baseRos + 50 * kMs, baseSteady + 50 * kMs, false);
    assert(!sync.inJumpRecovery());

    // 1. Positive wall-clock jump (+5.27 s)
    const int64_t jump1Steady = baseSteady + 100 * kMs;
    const int64_t jump1Ros = baseRos + 100 * kMs + 5270 * kMs;
    {
        const auto [s, ns] = splitNs(jump1Ros - 10 * kMs);
        const auto r = sync.convert(s, ns, jump1Ros, jump1Steady, false);
        assert(sync.inJumpRecovery());
        // Uncertain during jump -> never presented as fresh steadyNow!
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::ClockJumpUncertain);
        assert(r.timePoint.nanoseconds() == 0);
    }

    // 2. Negative wall-clock snapback (-5.17 s) 50 ms later (WSL2 pattern)
    const int64_t jump2Steady = jump1Steady + 50 * kMs;
    const int64_t jump2Ros = jump1Ros + 50 * kMs - 5170 * kMs;
    sync.observeClocks(jump2Ros, jump2Steady, false);
    assert(sync.inJumpRecovery());

    // Still uncertain at +100 ms (< 150 ms stabilization span)
    {
        const int64_t st = jump2Steady + 100 * kMs;
        const int64_t rs = jump2Ros + 100 * kMs;
        const auto [s, ns] = splitNs(rs - 15 * kMs);
        const auto r = sync.convert(s, ns, rs, st, false);
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::ClockJumpUncertain);
    }

    // Stabilized after 180 ms of steady lockstep ticks -> re-locks offset!
    const int64_t stabSteady = jump2Steady + 200 * kMs;
    const int64_t stabRos = jump2Ros + 200 * kMs;
    sync.observeClocks(jump2Ros + 150 * kMs, jump2Steady + 150 * kMs, false);
    sync.observeClocks(stabRos, stabSteady, false);
    assert(!sync.inJumpRecovery());

    // Subsequent valid observation after recovery processes with exact 25 ms latency!
    {
        const auto [s, ns] = splitNs(stabRos + 30 * kMs - 25 * kMs);
        const auto r = sync.convert(s, ns, stabRos + 30 * kMs, stabSteady + 30 * kMs, false);
        assert(r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::Ok);
        assert(std::abs(r.ageMs - 25.0) < kEps);
    }

    // 3. Sustained negative jump (-3.0 s) and lingering pre-jump header rejected as FutureHeader!
    const int64_t negSteady = stabSteady + 100 * kMs;
    const int64_t negRos = stabRos + 100 * kMs - 3000 * kMs;
    sync.observeClocks(negRos, negSteady, false);
    assert(sync.inJumpRecovery());
    sync.observeClocks(negRos + 80 * kMs, negSteady + 80 * kMs, false);
    sync.observeClocks(negRos + 240 * kMs, negSteady + 240 * kMs, false);
    assert(!sync.inJumpRecovery());
    // Header stamped with the pre-jump wall clock looks ~2.7 s in the future -> rejected!
    {
        const auto [s, ns] = splitNs(stabRos + 80 * kMs);
        const auto r = sync.convert(s, ns, negRos + 260 * kMs, negSteady + 260 * kMs, false);
        assert(!r.valid);
        assert(r.status == brain_time::HeaderTimeStatus::FutureHeader);
    }
    // Fresh post-jump header works cleanly!
    {
        const auto [s, ns] = splitNs(negRos + 250 * kMs);
        const auto r = sync.convert(s, ns, negRos + 270 * kMs, negSteady + 270 * kMs, false);
        assert(r.valid);
        assert(std::abs(r.ageMs - 20.0) < kEps);
    }
}

void testSimClockPauseResumeAndBackwardReset()
{
    brain_time::HeaderTimeSync sync;
    const int64_t simT = 50LL * kSec;

    // Normal advance
    assert(!sync.observeClocks(simT, 10LL * kSec, true));
    assert(!sync.observeClocks(simT + 40 * kMs, 10LL * kSec + 40 * kMs, true));

    // Pause (/clock frozen at simT + 40 ms while steady wall keeps advancing)
    assert(!sync.observeClocks(simT + 40 * kMs, 11LL * kSec, true));
    {
        const auto [s, ns] = splitNs(simT + 20 * kMs);
        const auto r = sync.convert(s, ns, simT + 40 * kMs, 11LL * kSec + 50 * kMs, true);
        assert(r.valid);
        assert(!r.simClockReset);
        assert(r.timePoint.get_clock_type() == RCL_ROS_TIME);
        assert(std::abs(r.ageMs - 20.0) < kEps);
    }

    // Resume (/clock advances again)
    assert(!sync.observeClocks(simT + 100 * kMs, 12LL * kSec, true));

    // Delayed sim message (1000 ms old in /clock) preserves exact 1000 ms age
    {
        const auto [s, ns] = splitNs(simT + 100 * kMs - 1000 * kMs);
        const auto r = sync.convert(s, ns, simT + 100 * kMs, 12LL * kSec + 10 * kMs, true);
        assert(r.valid);
        assert(std::abs(r.ageMs - 1000.0) < kEps);
    }

    // Backward /clock reset (e.g., sim restart from 50.1 s back to 1.0 s)
    assert(sync.observeClocks(1LL * kSec, 13LL * kSec, true));
    // Valid new header at 0.98 s works cleanly after reset
    {
        const auto [s, ns] = splitNs(980 * kMs);
        const auto r = sync.convert(s, ns, 1LL * kSec, 13LL * kSec + 10 * kMs, true);
        assert(r.valid);
        assert(!r.simClockReset);
        assert(std::abs(r.ageMs - 20.0) < kEps);
    }
}

void testRerunLogTimeResolution()
{
    // Real mode: capture 80 ms before receive on ROS epoch timeline
    const int64_t rosNow = 1'798'421'500LL * kSec + 500 * kMs;
    const auto [capS, capNs] = splitNs(rosNow - 80 * kMs);
    const double logCap = brain_time::resolveRerunLogTimeSeconds(capS, capNs, rosNow);
    const double logNow = static_cast<double>(rosNow) * 1e-9;
    assert(std::abs((logNow - logCap) - 0.080) < 1e-6);

    // Sim mode (/clock = 101.35 s, capture at 101.27 s)
    const int64_t simNow = 101LL * kSec + 350 * kMs;
    const auto [simCapS, simCapNs] = splitNs(simNow - 80 * kMs);
    const double simLogCap = brain_time::resolveRerunLogTimeSeconds(simCapS, simCapNs, simNow);
    assert(std::abs(simLogCap - 101.270) < 1e-6);

    // Missing / invalid header -> falls back explicitly to rosNow (never epoch 0.0)
    assert(std::abs(brain_time::resolveRerunLogTimeSeconds(0, 0, rosNow) - logNow) < 1e-6);
    assert(std::abs(brain_time::resolveRerunLogTimeSeconds(-1, 0, simNow) - 101.350) < 1e-6);
}

void testConcurrentThreadSafety()
{
    brain_time::HeaderTimeSync sync;
    const int64_t baseRos = 1'798'420'000LL * kSec;
    const int64_t baseSteady = 500LL * kSec;
    sync.observeClocks(baseRos, baseSteady, false);

    std::vector<std::thread> threads;
    for (int tid = 0; tid < 4; ++tid) {
        threads.emplace_back([&, tid]() {
            for (int i = 1; i <= 200; ++i) {
                const int64_t dt = i * 10 * kMs;
                const int64_t rosNow = baseRos + dt;
                const int64_t steadyNow = baseSteady + dt;
                if (tid == 0) {
                    sync.observeClocks(rosNow, steadyNow, false);
                } else {
                    const auto [s, ns] = splitNs(rosNow - 15 * kMs);
                    const auto r = sync.convert(s, ns, rosNow, steadyNow, false);
                    assert(r.valid);
                }
            }
        });
    }
    for (auto &t : threads) t.join();
}

} // namespace

int main()
{
    testNormalAndDelayedHeadersRealMode();
    testEmptyNegativeAndFutureHeaders();
    testOutOfOrderAndExpiredDoNotCorruptTrajectory();
    testPositiveAndNegativeWallClockJumpsAndRecovery();
    testSimClockPauseResumeAndBackwardReset();
    testRerunLogTimeResolution();
    testConcurrentThreadSafety();
    std::cout << "All header time sync & Rerun timeline tests PASSED." << std::endl;
    return 0;
}
