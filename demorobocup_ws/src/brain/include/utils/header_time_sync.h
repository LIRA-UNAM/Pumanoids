#pragma once

#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>

#include <rclcpp/time.hpp>

namespace brain_time {

struct HeaderTimeSyncConfig {
    // Wall-vs-monotonic offset change larger than this indicates a local wall-clock step.
    int64_t jumpThresholdNs = 50'000'000LL;        // 50 ms
    // Minimum stable monotonic span after a detected wall-clock jump before re-locking offset.
    int64_t recoveryStableSpanNs = 150'000'000LL;  // 150 ms
    // Minimum consecutive stable clock observations required to exit jump recovery.
    int minStableSamplesAfterJump = 2;
    // Allowed cross-process / thread scheduling skew for slightly ahead headers.
    int64_t maxFutureSkewNs = 50'000'000LL;        // 50 ms
    // Backward /clock delta larger than this triggers a simulation clock reset.
    int64_t simClockResetThresholdNs = 1'000'000LL; // 1 ms
};

enum class HeaderTimeStatus {
    Ok = 0,
    EmptyOrInvalidHeader,
    FutureHeader,
    ClockJumpUncertain,
};

struct HeaderTimeResult {
    bool valid = false;
    rclcpp::Time timePoint{0, 0, RCL_ROS_TIME};
    HeaderTimeStatus status = HeaderTimeStatus::EmptyOrInvalidHeader;
    double ageMs = std::numeric_limits<double>::infinity();
    bool simClockReset = false;
};

// Returns true iff a ROS header stamp is explicitly populated and non-negative.
inline bool isValidHeaderStamp(int32_t sec, uint32_t nanosec)
{
    if (sec < 0) return false;
    if (sec == 0 && nanosec == 0) return false;
    if (nanosec >= 1'000'000'000U) return false;
    return true;
}

// Resolve the timestamp (in seconds) to write onto Rerun's ROS "time" timeline:
// - When the header has a valid ROS capture stamp, preserve it directly (keeping
//   the real capture-vs-receive latency on the same ROS or /clock axis as setTimeNow).
// - When the header stamp is missing or invalid, fall back explicitly to rosNowNs
//   so Rerun never plots an entity at epoch 0.0.
inline double resolveRerunLogTimeSeconds(int32_t hdrSec, uint32_t hdrNanosec, int64_t rosNowNs)
{
    if (isValidHeaderStamp(hdrSec, hdrNanosec)) {
        return static_cast<double>(hdrSec) + static_cast<double>(hdrNanosec) * 1e-9;
    }
    return static_cast<double>(rosNowNs) * 1e-9;
}

// Validates whether an observation timestamp is valid, within [ -maxFutureSkewMs, maxAgeMs ],
// and not older than the last accepted timestamp on the same clock.
inline bool isObservationFreshAndOrdered(const rclcpp::Time &obsTime,
                                         const rclcpp::Time &lastAcceptedTime,
                                         const rclcpp::Time &now,
                                         double maxAgeMs,
                                         double maxFutureSkewMs = 50.0)
{
    if (obsTime.nanoseconds() <= 0 || obsTime.get_clock_type() != now.get_clock_type()) {
        return false;
    }
    const double ageMs = static_cast<double>((now - obsTime).nanoseconds()) / 1e6;
    if (!std::isfinite(ageMs) || ageMs < -maxFutureSkewMs || ageMs > maxAgeMs) {
        return false;
    }
    if (lastAcceptedTime.nanoseconds() > 0 &&
        lastAcceptedTime.get_clock_type() == obsTime.get_clock_type() &&
        obsTime < lastAcceptedTime) {
        return false;
    }
    return true;
}

// Thread-safe converter from incoming ROS message headers (wall time or /clock)
// into Brain's internal monotonic clock domain without hiding genuinely delayed
// detections behind a fixed age clamp.
class HeaderTimeSync {
public:
    explicit HeaderTimeSync(const HeaderTimeSyncConfig &cfg = {}) : cfg_(cfg) {}

    // Observe the node's ROS clock and monotonic steady clock independently of any
    // message header. Returns true iff useSimTime==true and /clock stepped backward.
    bool observeClocks(int64_t rosNowNs, int64_t steadyNowNs, bool useSimTime)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return observeClocksLocked(rosNowNs, steadyNowNs, useSimTime);
    }

    HeaderTimeResult convert(int32_t hdrSec,
                             uint32_t hdrNanosec,
                             int64_t rosNowNs,
                             int64_t steadyNowNs,
                             bool useSimTime)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const bool simReset = observeClocksLocked(rosNowNs, steadyNowNs, useSimTime);
        const rcl_clock_type_t outClockType = useSimTime ? RCL_ROS_TIME : RCL_STEADY_TIME;

        HeaderTimeResult res{};
        res.timePoint = rclcpp::Time(0, 0, outClockType);
        res.simClockReset = simReset;

        if (!isValidHeaderStamp(hdrSec, hdrNanosec)) {
            res.status = HeaderTimeStatus::EmptyOrInvalidHeader;
            return res;
        }

        const int64_t hdrNs =
            static_cast<int64_t>(hdrSec) * 1'000'000'000LL + static_cast<int64_t>(hdrNanosec);

        if (useSimTime) {
            const int64_t ageNs = rosNowNs - hdrNs;
            if (ageNs < -cfg_.maxFutureSkewNs) {
                res.status = HeaderTimeStatus::FutureHeader;
                return res;
            }
            const int64_t clampedNs = (ageNs < 0) ? rosNowNs : hdrNs;
            res.valid = true;
            res.status = HeaderTimeStatus::Ok;
            res.timePoint = rclcpp::Time(clampedNs, RCL_ROS_TIME);
            res.ageMs = static_cast<double>(rosNowNs - clampedNs) / 1e6;
            return res;
        }

        if (inJumpRecovery_) {
            // While wall-vs-steady offset is jumping/recovering, a header's true age is
            // indeterminate; never present an uncertain sample as brand-new steadyNow.
            res.status = HeaderTimeStatus::ClockJumpUncertain;
            return res;
        }

        const int64_t mappedSteadyNs = hdrNs - stableOffsetNs_;
        const int64_t ageNs = steadyNowNs - mappedSteadyNs;
        if (ageNs < -cfg_.maxFutureSkewNs) {
            res.status = HeaderTimeStatus::FutureHeader;
            return res;
        }
        if (mappedSteadyNs <= 0) {
            res.status = HeaderTimeStatus::EmptyOrInvalidHeader;
            return res;
        }

        const int64_t finalSteadyNs = (ageNs < 0) ? steadyNowNs : mappedSteadyNs;
        res.valid = true;
        res.status = HeaderTimeStatus::Ok;
        res.timePoint = rclcpp::Time(finalSteadyNs, RCL_STEADY_TIME);
        res.ageMs = static_cast<double>(steadyNowNs - finalSteadyNs) / 1e6;
        return res;
    }

    bool inJumpRecovery() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return inJumpRecovery_;
    }

private:
    bool observeClocksLocked(int64_t rosNowNs, int64_t steadyNowNs, bool useSimTime)
    {
        if (useSimTime) {
            bool steppedBack = false;
            if (hasSimClock_ && rosNowNs < lastSimNowNs_ - cfg_.simClockResetThresholdNs) {
                steppedBack = true;
            }
            lastSimNowNs_ = rosNowNs;
            hasSimClock_ = true;
            return steppedBack;
        }

        const int64_t currentOffsetNs = rosNowNs - steadyNowNs;
        if (!hasOffsetSample_) {
            hasOffsetSample_ = true;
            lastOffsetNs_ = currentOffsetNs;
            stableOffsetNs_ = currentOffsetNs;
            lastSteadyNowNs_ = steadyNowNs;
            inJumpRecovery_ = false;
            consecutiveStableSamples_ = 1;
            return false;
        }

        const int64_t offsetDeltaNs = currentOffsetNs - lastOffsetNs_;
        lastOffsetNs_ = currentOffsetNs;

        if (std::abs(offsetDeltaNs) > cfg_.jumpThresholdNs) {
            inJumpRecovery_ = true;
            recoveryStartSteadyNs_ = steadyNowNs;
            consecutiveStableSamples_ = 0;
        } else if (inJumpRecovery_) {
            ++consecutiveStableSamples_;
            if (consecutiveStableSamples_ >= cfg_.minStableSamplesAfterJump &&
                (steadyNowNs - recoveryStartSteadyNs_) >= cfg_.recoveryStableSpanNs) {
                stableOffsetNs_ = currentOffsetNs;
                inJumpRecovery_ = false;
            }
        } else {
            // Track gentle sub-threshold NTP slew smoothly while clocks agree.
            stableOffsetNs_ = currentOffsetNs;
        }
        lastSteadyNowNs_ = steadyNowNs;
        return false;
    }

    HeaderTimeSyncConfig cfg_;
    mutable std::mutex mutex_;
    bool hasOffsetSample_ = false;
    int64_t lastOffsetNs_ = 0;
    int64_t stableOffsetNs_ = 0;
    int64_t lastSteadyNowNs_ = 0;
    bool inJumpRecovery_ = false;
    int64_t recoveryStartSteadyNs_ = 0;
    int consecutiveStableSamples_ = 0;

    bool hasSimClock_ = false;
    int64_t lastSimNowNs_ = 0;
};

} // namespace brain_time
