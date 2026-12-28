#pragma once

#include <algorithm>
#include <array>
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

    // Never rush forward into high-speed rockets (>6.5 m/s) or imminent arrivals (<0.75 s):
    // charging forward splits the robot's stride wide open (inviting nutmegs) and steals
    // lateral acceleration from the walk policy. Hold the block line laterally instead.
    if (in.ballSpeed > 6.5 || in.lineTimeToInterceptSec < 0.75) {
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

    // Anisotropic reach model: T1/K1 walk ~2x faster forward (vx_max) than sideways (vy_max).
    // Stepping forward diagonally narrows cross-body shot angles dramatically instead of
    // waiting on the goal line at pure lateral strafe speed.
    const double vxReach = std::max(0.35, std::max(out.adaptiveReachSpeed, in.robotSpeedMax));
    const double vxBackReach = std::max(0.25, 0.50 * vxReach);
    const double vyReach = std::max(0.25, 0.56 * vxReach);
    const double safetySec = std::max(0.0, in.safetyTimeSec);

    auto anisotropicArriveTime = [&](double tx, double ty) -> double {
        const double dx = tx - in.robotPose.x;
        const double dy = ty - in.robotPose.y;
        const double tX = dx >= 0.0 ? (dx / vxReach) : (-dx / vxBackReach);
        const double tY = std::abs(dy) / vyReach;
        return std::max(tX, tY) + safetySec;
    };

    const double lineArriveTime = anisotropicArriveTime(out.targetField.x, out.targetField.y);
    double bestDeficit = lineArriveTime - out.targetTimeSec;
    bool hasBetterForward = false;
    Point2D bestForwardField = out.targetField;
    double bestForwardTime = out.targetTimeSec;

    for (double forward = maxForward; forward >= step * 0.5; forward -= step) {
        const double candX = lineX + forward;
        const double fracFromBall = std::clamp(
            (in.ballField.x - candX) / dxBallToLine, 0.0, 1.0);
        const double candY = std::clamp(
            in.ballField.y + rayDy * fracFromBall, -in.lateralLimit, in.lateralLimit);
        const double ballTravelDist = totalRayDist * fracFromBall;
        const double candBallTime = timeForDistanceWithDecel(
            in.ballSpeed, std::max(0.0, in.deceleration), ballTravelDist);
        if (!std::isfinite(candBallTime) || candBallTime < 0.08) continue;

        const double robotArriveTime = anisotropicArriveTime(candX, candY);
        if (robotArriveTime <= candBallTime) {
            out.targetField = {candX, candY};
            out.targetTimeSec = candBallTime;
            out.forwardActive = true;
            return out;
        }
        // Even if the shot narrowly beats the robot at the goal line, cut the angle forward
        // ONLY when the robot can actually reach candX near ball arrival (deficit <= 0.22s),
        // so it never runs toward a forward point the ball already passed long earlier.
        const double deficit = robotArriveTime - candBallTime;
        const double lateralReduction =
            std::abs(out.targetField.y - in.robotPose.y) - std::abs(candY - in.robotPose.y);
        if (deficit <= 0.22 && lateralReduction > 0.12 && deficit < bestDeficit - 0.04) {
            bestDeficit = deficit;
            hasBetterForward = true;
            bestForwardField = {candX, candY};
            bestForwardTime = candBallTime;
        }
    }

    if (hasBetterForward) {
        out.targetField = bestForwardField;
        out.targetTimeSec = bestForwardTime;
        out.forwardActive = true;
        return out;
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

struct ImmFilterConfig {
    double deceleration = 0.50;
    double rollAccelNoise = 0.65;
    double maneuverAccelNoise = 12.0;
    double measNoiseBase = 0.05;
    double measNoisePerMeter = 0.025;
    double aerialMeasNoise = 0.22;
    double maxInterceptStd = 1.10;
    double pRollStay = 0.94;
    double pManeuverStay = 0.75;
    double resetGapSec = 0.85;
};

// Lightweight, deterministic 2-model Interacting Multiple Model Extended Kalman Filter
// (Model 0: physical rolling deceleration, Model 1: high-acceleration deflection/bounce).
class ImmBallTracker {
public:
    void reset() {
        initialized_ = false;
        sampleCount_ = 0;
        firstTimeSec_ = 0.0;
        lastTimeSec_ = 0.0;
        mu_ = {0.85, 0.15};
        lastResidualRms_ = 0.0;
        hasLastObs_ = false;
    }

    bool isInitialized() const { return initialized_; }
    std::size_t sampleCount() const { return sampleCount_; }
    double lastTimeSec() const { return lastTimeSec_; }
    double maneuverProbability() const { return mu_[1]; }

    void update(double timeSec,
                double measX,
                double measY,
                double rangeToRobot,
                bool isAerialCorrected,
                const ImmFilterConfig &cfg)
    {
        if (!std::isfinite(timeSec) || !std::isfinite(measX) || !std::isfinite(measY)) {
            return;
        }
        const double sigmaZ = isAerialCorrected
            ? std::max(0.08, cfg.aerialMeasNoise)
            : std::clamp(
                  cfg.measNoiseBase + cfg.measNoisePerMeter * std::max(0.0, rangeToRobot),
                  0.02,
                  0.35);
        const double rVar = sigmaZ * sigmaZ;

        if (!initialized_ || (timeSec - lastTimeSec_) > std::max(0.25, cfg.resetGapSec) ||
            timeSec < lastTimeSec_ - 1e-4) {
            initFirst(timeSec, measX, measY, rVar);
            return;
        }

        const double dt = timeSec - lastTimeSec_;
        if (dt <= 1e-4) {
            return;
        }

        if (sampleCount_ == 1) {
            // Two-point velocity initialization avoids slow zero-velocity startup lag.
            // Clamp 2D speed magnitude (preserving ray direction) so diagonal 2-point
            // jumps stay below max_speed (16.0 m/s) instead of triggering speed_above_maximum.
            double vx = (measX - lastObsX_) / dt;
            double vy = (measY - lastObsY_) / dt;
            const double rawSpeed = std::hypot(vx, vy);
            constexpr double kMaxInitSpeed = 15.5;
            if (std::isfinite(rawSpeed) && rawSpeed > kMaxInitSpeed) {
                const double scale = kMaxInitSpeed / rawSpeed;
                vx *= scale;
                vy *= scale;
            }
            const double vVar = std::clamp(2.0 * rVar / (dt * dt) + 0.25, 0.25, 9.0);
            for (int m = 0; m < 2; ++m) {
                x_[m] = {measX, measY, vx, vy};
                P_[m] = makeDiag(rVar, rVar, vVar, vVar);
                // Position-velocity correlation from 2-point differencing
                P_[m][0 * 4 + 2] = rVar / dt;
                P_[m][2 * 4 + 0] = rVar / dt;
                P_[m][1 * 4 + 3] = rVar / dt;
                P_[m][3 * 4 + 1] = rVar / dt;
            }
            mu_ = {0.85, 0.15};
            lastObsX_ = measX;
            lastObsY_ = measY;
            lastTimeSec_ = timeSec;
            sampleCount_ = 2;
            lastResidualRms_ = 0.0;
            combineEstimates();
            return;
        }

        // Step 1: IMM Interaction / Mixing
        const double p00 = std::clamp(cfg.pRollStay, 0.5, 0.99);
        const double p01 = 1.0 - p00;
        const double p11 = std::clamp(cfg.pManeuverStay, 0.2, 0.98);
        const double p10 = 1.0 - p11;
        const double trans[2][2] = {{p00, p01}, {p10, p11}};

        double cBar[2] = {
            trans[0][0] * mu_[0] + trans[1][0] * mu_[1],
            trans[0][1] * mu_[0] + trans[1][1] * mu_[1],
        };
        cBar[0] = std::max(1e-9, cBar[0]);
        cBar[1] = std::max(1e-9, cBar[1]);

        State xMix[2];
        Mat4 Pmix[2];
        for (int j = 0; j < 2; ++j) {
            const double w0 = (trans[0][j] * mu_[0]) / cBar[j];
            const double w1 = (trans[1][j] * mu_[1]) / cBar[j];
            for (int k = 0; k < 4; ++k) {
                xMix[j][k] = w0 * x_[0][k] + w1 * x_[1][k];
            }
            Pmix[j].fill(0.0);
            const double ws[2] = {w0, w1};
            for (int i = 0; i < 2; ++i) {
                double dx[4];
                for (int k = 0; k < 4; ++k) dx[k] = x_[i][k] - xMix[j][k];
                for (int r = 0; r < 4; ++r) {
                    for (int c = 0; c < 4; ++c) {
                        Pmix[j][r * 4 + c] += ws[i] * (P_[i][r * 4 + c] + dx[r] * dx[c]);
                    }
                }
            }
        }

        // Step 2: Mode-matched EKF Predict + Update
        const double qAcc[2] = {
            std::max(0.05, cfg.rollAccelNoise),
            std::max(1.0, cfg.maneuverAccelNoise),
        };
        double logLik[2] = {0.0, 0.0};
        double innovSq[2] = {0.0, 0.0};

        for (int j = 0; j < 2; ++j) {
            State xp = xMix[j];
            Mat4 Pp = Pmix[j];
            predictModel(xp, Pp, dt, cfg.deceleration, qAcc[j], j == 1);

            // Innovation y = z - H*xp
            const double y0 = measX - xp[0];
            const double y1 = measY - xp[1];
            innovSq[j] = y0 * y0 + y1 * y1;

            // S = H*P*H^T + R (2x2)
            const double s00 = Pp[0] + rVar;
            const double s01 = Pp[1];
            const double s10 = Pp[4];
            const double s11 = Pp[5] + rVar;
            const double det = s00 * s11 - s01 * s10;
            if (!std::isfinite(det) || det <= 1e-12) {
                x_[j] = xp;
                P_[j] = Pp;
                logLik[j] = -50.0;
                continue;
            }
            const double invDet = 1.0 / det;
            const double si00 = s11 * invDet;
            const double si01 = -s01 * invDet;
            const double si10 = -s10 * invDet;
            const double si11 = s00 * invDet;

            // Mahalanobis distance^2
            const double d2 = y0 * (si00 * y0 + si01 * y1) + y1 * (si10 * y0 + si11 * y1);
            logLik[j] = -0.5 * (std::log(det) + std::min(d2, 80.0));

            // Kalman gain K = P * H^T * S^-1 (4x2)
            double K[4][2];
            for (int r = 0; r < 4; ++r) {
                const double p0 = Pp[r * 4 + 0];
                const double p1 = Pp[r * 4 + 1];
                K[r][0] = p0 * si00 + p1 * si10;
                K[r][1] = p0 * si01 + p1 * si11;
            }

            for (int r = 0; r < 4; ++r) {
                x_[j][r] = xp[r] + K[r][0] * y0 + K[r][1] * y1;
            }
            // Joseph-like symmetric update: P = (I - K H) P
            Mat4 Pnew{};
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    Pnew[r * 4 + c] = Pp[r * 4 + c] - K[r][0] * Pp[0 * 4 + c] - K[r][1] * Pp[1 * 4 + c];
                }
            }
            // Symmetrize & floor diagonal for numerical stability
            for (int r = 0; r < 4; ++r) {
                for (int c = r; c < 4; ++c) {
                    const double avg = 0.5 * (Pnew[r * 4 + c] + Pnew[c * 4 + r]);
                    P_[j][r * 4 + c] = avg;
                    P_[j][c * 4 + r] = avg;
                }
                P_[j][r * 4 + r] = std::max(1e-6, P_[j][r * 4 + r]);
            }
        }

        // Step 3: Mode probability update (log-sum-exp stabilized)
        const double maxLog = std::max(logLik[0], logLik[1]);
        double u0 = cBar[0] * std::exp(logLik[0] - maxLog);
        double u1 = cBar[1] * std::exp(logLik[1] - maxLog);
        const double uSum = u0 + u1;
        if (uSum > 1e-12 && std::isfinite(uSum)) {
            mu_[0] = std::clamp(u0 / uSum, 0.02, 0.98);
            mu_[1] = 1.0 - mu_[0];
        }

        lastObsX_ = measX;
        lastObsY_ = measY;
        lastTimeSec_ = timeSec;
        ++sampleCount_;
        const double blendedInnov = mu_[0] * innovSq[0] + mu_[1] * innovSq[1];
        lastResidualRms_ = 0.65 * lastResidualRms_ + 0.35 * std::sqrt(std::max(0.0, blendedInnov));
        combineEstimates();
    }

    PredictionResult predictTrajectory(const PredictionConfig &config,
                                       const ImmFilterConfig &immCfg,
                                       double *interceptYStdOut = nullptr) const
    {
        PredictionResult result;
        if (interceptYStdOut) *interceptYStdOut = 0.0;
        if (!initialized_ || sampleCount_ < 2) {
            result.reason = "insufficient_samples";
            return result;
        }

        result.sampleSpanSec = std::max(0.0, lastTimeSec_ - firstTimeSec_);
        result.velocityX = xComb_[2];
        result.velocityY = xComb_[3];
        result.speed = std::hypot(result.velocityX, result.velocityY);
        result.fitComputed = true;
        result.residualRms = lastResidualRms_;

        // Convert velocity certainty into an intuitive [0, 1] confidence proxy for HUD/telemetry.
        const double vxStd = std::sqrt(std::max(1e-9, Pcomb_[2 * 4 + 2]));
        const double vyStd = std::sqrt(std::max(1e-9, Pcomb_[3 * 4 + 3]));
        const double speedSignal = std::max(0.25, std::abs(result.velocityX));
        result.rSquaredX = std::clamp(1.0 - (vxStd * vxStd) / (speedSignal * speedSignal + 0.15), 0.0, 1.0);
        const double vySignal = std::max(0.25, std::abs(result.velocityY));
        result.rSquaredY = std::clamp(1.0 - (vyStd * vyStd) / (vySignal * vySignal + 0.15), 0.0, 1.0);
        result.rSquared = std::min(result.rSquaredX, result.rSquaredY);

        // Guard against noisy 2-point lateral velocity sign flips on low/medium-speed shots:
        // only allow 2-sample fast trigger on high-SNR rockets (>= 7.0 m/s); slower shots
        // require at least 3 observations so the keeper never sprints the wrong way first.
        const std::size_t requiredSamples =
            (result.speed >= 7.0) ? config.minSamples : std::max<std::size_t>(config.minSamples, 3);
        if (sampleCount_ < requiredSamples) {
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
        if (result.residualRms > config.maxResidual * 2.5) {
            result.reason = "residual_above_maximum";
            return result;
        }
        result.valid = true;

        result.movingTowardOwnGoal = result.velocityX <= -std::abs(config.minTowardGoalSpeed);
        if (!result.movingTowardOwnGoal) {
            result.reason = "not_toward_own_goal";
            return result;
        }

        const double curX = xComb_[0];
        const double curY = xComb_[1];
        const double unitX = result.velocityX / result.speed;
        const double unitY = result.velocityY / result.speed;
        if (unitX >= -1e-9 || curX <= config.blockLineX) {
            result.reason = "already_past_block_line";
            return result;
        }

        const double travelToLine = (config.blockLineX - curX) / unitX;
        const double decel = std::max(0.0, config.deceleration);
        result.timeToBlock = timeForDistanceWithDecel(result.speed, decel, travelToLine);
        if (!std::isfinite(result.timeToBlock)) {
            result.reason = "stops_before_block_line";
            return result;
        }

        result.willReachBlockLine = true;
        result.interceptX = config.blockLineX;
        result.interceptY = curY + unitY * travelToLine;

        const double tPred = result.timeToBlock;
        const double varY = std::max(
            0.0,
            Pcomb_[1 * 4 + 1] + 2.0 * tPred * Pcomb_[1 * 4 + 3] + tPred * tPred * Pcomb_[3 * 4 + 3]);
        const double stdY = std::sqrt(varY);
        if (interceptYStdOut) *interceptYStdOut = stdY;

        const double threatHalfWidth = config.goalHalfWidth + std::max(0.0, config.goalMargin);
        // Scale intercept-Y uncertainty allowance with prediction horizon tPred so long-range
        // shots (tPred = 1.3 - 2.2s) trigger immediately after minSamples instead of waiting
        // ~0.8s for tPred to shrink.
        const double effectiveMaxStd = std::max(
            std::max(0.20, immCfg.maxInterceptStd),
            0.95 * std::min(tPred, 2.2));
        const bool uncertaintyOk = stdY <= effectiveMaxStd;
        result.threatensGoal =
            uncertaintyOk &&
            result.timeToBlock >= config.minTimeToBlock &&
            result.timeToBlock <= config.maxTimeToBlock &&
            std::abs(result.interceptY) <= threatHalfWidth;

        if (!uncertaintyOk) {
            result.reason = "uncertainty_above_maximum";
        } else if (result.timeToBlock < config.minTimeToBlock ||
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
            const double dist = travelDistanceWithDecel(result.speed, decel, futureTime);
            result.trajectory.push_back({
                lastTimeSec_ + futureTime,
                curX + unitX * dist,
                curY + unitY * dist,
            });
            if (decel > 1e-9 && futureTime >= result.speed / decel) {
                break;
            }
        }
        return result;
    }

private:
    using State = std::array<double, 4>;
    using Mat4 = std::array<double, 16>;

    static Mat4 makeDiag(double d0, double d1, double d2, double d3) {
        Mat4 m{};
        m.fill(0.0);
        m[0] = d0;
        m[5] = d1;
        m[10] = d2;
        m[15] = d3;
        return m;
    }

    static void predictModel(State &x, Mat4 &P, double dt, double decel, double sigmaAcc, bool isManeuver) {
        const double vx = x[2];
        const double vy = x[3];
        const double spd = std::hypot(vx, vy);
        double vxNew = vx;
        double vyNew = vy;
        double dx = vx * dt;
        double dy = vy * dt;
        if (spd > 1e-4 && decel > 1e-6) {
            const double dv = std::min(spd, decel * dt);
            const double newSpd = spd - dv;
            const double avgSpd = 0.5 * (spd + newSpd);
            const double ux = vx / spd;
            const double uy = vy / spd;
            dx = ux * avgSpd * dt;
            dy = uy * avgSpd * dt;
            vxNew = ux * newSpd;
            vyNew = uy * newSpd;
        }
        x[0] += dx;
        x[1] += dy;
        x[2] = vxNew;
        x[3] = vyNew;

        // Constant-velocity Jacobian F for covariance propagation + white-acceleration Q
        Mat4 F = makeDiag(1.0, 1.0, 1.0, 1.0);
        F[0 * 4 + 2] = dt;
        F[1 * 4 + 3] = dt;

        // FP = F * P
        Mat4 FP{};
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) s += F[r * 4 + k] * P[k * 4 + c];
                FP[r * 4 + c] = s;
            }
        }
        // P = FP * F^T + Q
        const double q = sigmaAcc * sigmaAcc;
        const double dt2 = dt * dt;
        const double dt3 = dt2 * dt;
        const double dt4 = dt2 * dt2;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                double s = 0.0;
                for (int k = 0; k < 4; ++k) s += FP[r * 4 + k] * F[c * 4 + k];
                P[r * 4 + c] = s;
            }
        }
        // Standard exact white-noise acceleration covariance Q (guaranteed PSD).
        const double qPos = 0.25 * dt4 * q;
        const double qPV = 0.50 * dt3 * q;
        const double qVel = dt2 * q;
        (void)isManeuver;

        P[0 * 4 + 0] += qPos;
        P[0 * 4 + 2] += qPV;
        P[2 * 4 + 0] += qPV;
        P[2 * 4 + 2] += qVel;

        P[1 * 4 + 1] += qPos;
        P[1 * 4 + 3] += qPV;
        P[3 * 4 + 1] += qPV;
        P[3 * 4 + 3] += qVel;
    }

    void initFirst(double timeSec, double measX, double measY, double rVar) {
        initialized_ = true;
        sampleCount_ = 1;
        firstTimeSec_ = timeSec;
        lastTimeSec_ = timeSec;
        lastObsX_ = measX;
        lastObsY_ = measY;
        hasLastObs_ = true;
        mu_ = {0.85, 0.15};
        lastResidualRms_ = 0.0;
        for (int m = 0; m < 2; ++m) {
            x_[m] = {measX, measY, 0.0, 0.0};
            P_[m] = makeDiag(rVar, rVar, 9.0, 9.0);
        }
        combineEstimates();
    }

    void combineEstimates() {
        for (int k = 0; k < 4; ++k) {
            xComb_[k] = mu_[0] * x_[0][k] + mu_[1] * x_[1][k];
        }
        Pcomb_.fill(0.0);
        for (int m = 0; m < 2; ++m) {
            double dx[4];
            for (int k = 0; k < 4; ++k) dx[k] = x_[m][k] - xComb_[k];
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    Pcomb_[r * 4 + c] += mu_[m] * (P_[m][r * 4 + c] + dx[r] * dx[c]);
                }
            }
        }
    }

    bool initialized_ = false;
    bool hasLastObs_ = false;
    std::size_t sampleCount_ = 0;
    double firstTimeSec_ = 0.0;
    double lastTimeSec_ = 0.0;
    double lastObsX_ = 0.0;
    double lastObsY_ = 0.0;
    double lastResidualRms_ = 0.0;
    std::array<double, 2> mu_{0.85, 0.15};
    std::array<State, 2> x_{};
    std::array<Mat4, 2> P_{};
    State xComb_{};
    Mat4 Pcomb_{};
};

} // namespace goalkeeper
