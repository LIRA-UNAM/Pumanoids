#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "../types.h"

namespace goalkeeper {

struct Observation {
    double timeSec = 0.0;
    double x = 0.0;
    double y = 0.0;
};

struct PredictionConfig {
    std::size_t minSamples = 3;
    double minSpanSec = 0.06;
    double minSpeed = 0.25;
    double maxSpeed = 8.0;
    double minTowardGoalSpeed = 0.30;
    double minRSquared = 0.80;
    double maxResidual = 0.25;
    double recencyWeight = 2.0;
    double deceleration = 0.40;
    double stepSec = 0.05;
    std::size_t stepCount = 60;
    double blockLineX = 0.0;
    double goalHalfWidth = 1.3;
    double goalMargin = 0.15;
    double minTimeToBlock = 0.08;
    double maxTimeToBlock = 3.00;
};

struct PredictionResult {
    bool fitComputed = false;
    bool valid = false;
    bool movingTowardOwnGoal = false;
    bool willReachBlockLine = false;
    bool threatensGoal = false;
    std::string reason = "insufficient_samples";
    double velocityX = 0.0;
    double velocityY = 0.0;
    double speed = 0.0;
    double rSquared = 0.0;
    double rSquaredX = 0.0;
    double rSquaredY = 0.0;
    double residualRms = std::numeric_limits<double>::infinity();
    double sampleSpanSec = 0.0;
    double timeToBlock = std::numeric_limits<double>::infinity();
    double interceptX = 0.0;
    double interceptY = 0.0;
    std::vector<Observation> trajectory;
};

namespace detail {

struct LinearFit {
    double slope = 0.0;
    double intercept = 0.0;
    double rSquared = 0.0;
    double residualSquared = 0.0;
};

inline LinearFit fitWeightedLine(const std::vector<double> &time,
                                 const std::vector<double> &value,
                                 double recencyWeight)
{
    LinearFit result;
    if (time.size() < 2 || time.size() != value.size()) return result;

    double meanTime = 0.0;
    double meanValue = 0.0;
    double weightSum = 0.0;
    const double safeWeight = std::max(1.0, recencyWeight);
    const double denom = static_cast<double>(time.size() - 1);
    for (std::size_t i = 0; i < time.size(); ++i) {
        const double progress = static_cast<double>(i) / denom;
        const double weight = 1.0 + (safeWeight - 1.0) * progress;
        meanTime += weight * time[i];
        meanValue += weight * value[i];
        weightSum += weight;
    }
    meanTime /= weightSum;
    meanValue /= weightSum;

    double covariance = 0.0;
    double varianceTime = 0.0;
    double totalSquared = 0.0;
    for (std::size_t i = 0; i < time.size(); ++i) {
        const double progress = static_cast<double>(i) / denom;
        const double weight = 1.0 + (safeWeight - 1.0) * progress;
        const double dt = time[i] - meanTime;
        const double dv = value[i] - meanValue;
        covariance += weight * dt * dv;
        varianceTime += weight * dt * dt;
        totalSquared += weight * dv * dv;
    }
    if (varianceTime <= 1e-12) return result;

    result.slope = covariance / varianceTime;
    result.intercept = meanValue - result.slope * meanTime;
    for (std::size_t i = 0; i < time.size(); ++i) {
        const double progress = static_cast<double>(i) / denom;
        const double weight = 1.0 + (safeWeight - 1.0) * progress;
        const double err = value[i] - (result.slope * time[i] + result.intercept);
        result.residualSquared += weight * err * err;
    }
    result.rSquared = totalSquared <= 1e-12
        ? (result.residualSquared <= 1e-12 ? 1.0 : 0.0)
        : std::clamp(1.0 - result.residualSquared / totalSquared, 0.0, 1.0);
    return result;
}

} // namespace detail

inline double travelDistanceWithDecel(double speed, double deceleration, double timeSec)
{
    if (timeSec <= 0.0 || speed <= 0.0) return 0.0;
    if (deceleration <= 1e-9) return speed * timeSec;
    const double stopTime = speed / deceleration;
    const double boundedTime = std::min(timeSec, stopTime);
    return speed * boundedTime - 0.5 * deceleration * boundedTime * boundedTime;
}

inline double timeForDistanceWithDecel(double speed, double deceleration, double distance)
{
    if (distance < 0.0 || speed <= 1e-9) {
        return std::numeric_limits<double>::infinity();
    }
    if (deceleration <= 1e-9) return distance / speed;
    const double discriminant = speed * speed - 2.0 * deceleration * distance;
    if (discriminant < 0.0) {
        return std::numeric_limits<double>::infinity();
    }
    return 2.0 * distance / (speed + std::sqrt(std::max(0.0, discriminant)));
}

inline double computeAllowedSampleJump(double dtSec,
                                       double maxSampleJump,
                                       bool dynamicJumpFilterEnabled,
                                       double maxBallSpeed,
                                       double jumpMargin)
{
    const double safeMax = std::max(0.05, maxSampleJump);
    if (!dynamicJumpFilterEnabled || !std::isfinite(dtSec) || dtSec <= 1e-4) {
        return safeMax;
    }
    return std::min(safeMax, std::max(0.5, maxBallSpeed) * dtSec + std::max(0.0, jumpMargin));
}

inline PredictionResult predictBallTrajectory(const std::vector<Observation> &observations,
                                              const PredictionConfig &config)
{
    PredictionResult result;
    if (observations.size() < 2) {
        return result;
    }

    const double firstTime = observations.front().timeSec;
    const double lastTime = observations.back().timeSec;
    if (!std::isfinite(firstTime) || !std::isfinite(lastTime)) {
        result.reason = "invalid_observation";
        return result;
    }
    result.sampleSpanSec = std::max(0.0, lastTime - firstTime);

    std::vector<double> time;
    std::vector<double> xs;
    std::vector<double> ys;
    time.reserve(observations.size());
    xs.reserve(observations.size());
    ys.reserve(observations.size());
    for (const auto &obs : observations) {
        if (!std::isfinite(obs.timeSec) || !std::isfinite(obs.x) || !std::isfinite(obs.y)) {
            result.reason = "invalid_observation";
            return result;
        }
        time.push_back(obs.timeSec - lastTime);
        xs.push_back(obs.x);
        ys.push_back(obs.y);
    }

    const detail::LinearFit fitX = detail::fitWeightedLine(time, xs, config.recencyWeight);
    const detail::LinearFit fitY = detail::fitWeightedLine(time, ys, config.recencyWeight);
    result.velocityX = fitX.slope;
    result.velocityY = fitY.slope;
    result.speed = std::hypot(result.velocityX, result.velocityY);
    result.rSquaredX = fitX.rSquared;
    result.rSquaredY = fitY.rSquared;
    result.fitComputed = true;
    result.rSquared = std::min(fitX.rSquared, fitY.rSquared);

    const double weightSum =
        static_cast<double>(observations.size()) *
        (1.0 + std::max(1.0, config.recencyWeight)) / 2.0;
    result.residualRms = std::sqrt(
        (fitX.residualSquared + fitY.residualSquared) / std::max(1.0, weightSum));

    if (observations.size() < config.minSamples) {
        result.reason = "insufficient_samples";
        return result;
    }
    if (result.sampleSpanSec < config.minSpanSec) {
        result.reason = "insufficient_span";
        return result;
    }
    if (result.speed < config.minSpeed) {
        result.reason = "speed_below_minimum";
        return result;
    }
    if (result.speed > config.maxSpeed) {
        result.reason = "speed_above_maximum";
        return result;
    }
    // Straight shots along X have near-zero Y variance, so gate on fitX.rSquared.
    if (fitX.rSquared < config.minRSquared) {
        result.reason = "r_squared_below_minimum";
        return result;
    }
    if (result.residualRms > config.maxResidual) {
        result.reason = "residual_above_maximum";
        return result;
    }
    result.valid = true;

    result.movingTowardOwnGoal = result.velocityX <= -std::abs(config.minTowardGoalSpeed);
    if (!result.movingTowardOwnGoal) {
        result.reason = "not_toward_own_goal";
        return result;
    }

    const Observation &latest = observations.back();
    const double unitX = result.velocityX / result.speed;
    const double unitY = result.velocityY / result.speed;
    if (unitX >= -1e-9 || latest.x <= config.blockLineX) {
        result.reason = "already_past_block_line";
        return result;
    }

    const double travelToLine = (config.blockLineX - latest.x) / unitX;
    result.timeToBlock = timeForDistanceWithDecel(
        result.speed, std::max(0.0, config.deceleration), travelToLine);
    if (!std::isfinite(result.timeToBlock)) {
        result.reason = "stops_before_block_line";
        return result;
    }

    result.willReachBlockLine = true;
    result.interceptX = config.blockLineX;
    result.interceptY = latest.y + unitY * travelToLine;
    const double threatHalfWidth = config.goalHalfWidth + std::max(0.0, config.goalMargin);
    result.threatensGoal =
        result.timeToBlock >= config.minTimeToBlock &&
        result.timeToBlock <= config.maxTimeToBlock &&
        std::abs(result.interceptY) <= threatHalfWidth;

    if (result.timeToBlock < config.minTimeToBlock ||
        result.timeToBlock > config.maxTimeToBlock) {
        result.reason = "time_outside_window";
    } else if (std::abs(result.interceptY) > threatHalfWidth) {
        result.reason = "outside_goal";
    } else {
        result.reason = "threat_detected";
    }

    const double stepSec = std::max(0.01, config.stepSec);
    for (std::size_t i = 1; i <= config.stepCount; ++i) {
        const double futureTime = stepSec * static_cast<double>(i);
        const double dist = travelDistanceWithDecel(
            result.speed, std::max(0.0, config.deceleration), futureTime);
        result.trajectory.push_back({
            lastTime + futureTime,
            latest.x + unitX * dist,
            latest.y + unitY * dist,
        });
        if (config.deceleration > 1e-9 && futureTime >= result.speed / config.deceleration) {
            break;
        }
    }
    return result;
}

struct ForwardInterceptInput {
    bool enabled = true;
    Pose2D robotPose{};
    Point ballField{};
    Point2D lineIntercept{};
    double lineTimeToInterceptSec = 0.0;
    double ballSpeed = 0.0;
    double deceleration = 0.40;
    double measuredRobotSpeed = 0.0;
    double lateralLimit = 1.50;

    double maxForwardDistance = 0.90;
    double frontMaxForwardDistance = 1.40;
    double frontMinForwardDistance = 0.35;
    double frontLateralThreshold = 0.25;
    double minBallSeparation = 0.25;
    double searchStep = 0.05;
    double robotSpeedMin = 0.30;
    double robotSpeedMax = 0.85;
    double measuredSpeedGain = 1.15;
    double safetyTimeSec = 0.12;
};

struct ForwardInterceptResult {
    Point2D targetField{};
    double targetTimeSec = 0.0;
    bool forwardActive = false;
    bool frontIntercept = false;
    double adaptiveReachSpeed = 0.0;
};

inline ForwardInterceptResult computeForwardIntercept(const ForwardInterceptInput &in)
{
    ForwardInterceptResult out{};
    out.targetField.x = in.lineIntercept.x;
    out.targetField.y = std::clamp(in.lineIntercept.y, -in.lateralLimit, in.lateralLimit);
    out.targetTimeSec = std::max(0.0, in.lineTimeToInterceptSec);
    out.adaptiveReachSpeed = std::clamp(
        in.measuredRobotSpeed * in.measuredSpeedGain,
        in.robotSpeedMin,
        in.robotSpeedMax);

    if (!in.enabled || in.ballSpeed <= 1e-4) {
        return out;
    }

    const double lineX = in.lineIntercept.x;
    const double dxBallToLine = in.ballField.x - lineX;
    if (dxBallToLine <= in.minBallSeparation + 1e-3) {
        return out;
    }

    const bool isFront =
        std::abs(out.targetField.y - in.robotPose.y) <= std::max(0.05, in.frontLateralThreshold);
    out.frontIntercept = isFront;

    const double configuredMaxForward = isFront
        ? std::max(0.0, in.frontMaxForwardDistance)
        : std::max(0.0, in.maxForwardDistance);
    const double ballLimitedForward = std::max(0.0, dxBallToLine - std::max(0.05, in.minBallSeparation));
    const double maxForward = std::min(configuredMaxForward, ballLimitedForward);
    const double step = std::max(0.02, in.searchStep);
    if (maxForward < step * 0.5) {
        return out;
    }

    const double rayDx = in.lineIntercept.x - in.ballField.x;
    const double rayDy = in.lineIntercept.y - in.ballField.y;
    const double totalRayDist = std::hypot(rayDx, rayDy);
    if (totalRayDist <= 1e-6) {
        return out;
    }

    for (double forward = maxForward; forward >= step * 0.5; forward -= step) {
        const double candX = lineX + forward;
        const double fracFromBall = std::clamp(
            (in.ballField.x - candX) / dxBallToLine, 0.0, 1.0);
        const double candY = std::clamp(
            in.ballField.y + rayDy * fracFromBall, -in.lateralLimit, in.lateralLimit);
        const double ballTravelDist = totalRayDist * fracFromBall;
        const double candBallTime = timeForDistanceWithDecel(
            in.ballSpeed, std::max(0.0, in.deceleration), ballTravelDist);
        if (!std::isfinite(candBallTime)) continue;

        const double robotDist = std::hypot(candX - in.robotPose.x, candY - in.robotPose.y);
        const double robotArriveTime =
            robotDist / std::max(0.1, out.adaptiveReachSpeed) + std::max(0.0, in.safetyTimeSec);
        if (robotArriveTime <= candBallTime) {
            out.targetField = {candX, candY};
            out.targetTimeSec = candBallTime;
            out.forwardActive = true;
            return out;
        }
    }

    // Front-shot minimum advance fallback so centered shots don't roll between stationary feet.
    if (isFront && in.frontMinForwardDistance > 1e-3) {
        const double minAdv = std::min(maxForward, in.frontMinForwardDistance);
        if (minAdv >= step * 0.5) {
            const double candX = lineX + minAdv;
            const double fracFromBall = std::clamp(
                (in.ballField.x - candX) / dxBallToLine, 0.0, 1.0);
            const double candY = std::clamp(
                in.ballField.y + rayDy * fracFromBall, -in.lateralLimit, in.lateralLimit);
            const double candBallTime = timeForDistanceWithDecel(
                in.ballSpeed, std::max(0.0, in.deceleration), totalRayDist * fracFromBall);
            if (std::isfinite(candBallTime)) {
                out.targetField = {candX, candY};
                out.targetTimeSec = candBallTime;
                out.forwardActive = true;
            }
        }
    }
    return out;
}

} // namespace goalkeeper
