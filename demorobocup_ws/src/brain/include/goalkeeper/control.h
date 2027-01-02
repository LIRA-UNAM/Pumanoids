#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "goalkeeper/config.h"
#include "goalkeeper/types.h"
#include "../types.h"

namespace goalkeeper {

inline VelocityCommand clampVelocityToRobotLimits(const VelocityCommand &cmd,
                                                  double vxMax,
                                                  double vxMin,
                                                  double vyLimit,
                                                  double vthetaLimit)
{
    return {
        std::clamp(cmd.vx, vxMin, vxMax),
        std::clamp(cmd.vy, -std::abs(vyLimit), std::abs(vyLimit)),
        std::clamp(cmd.vtheta, -std::abs(vthetaLimit), std::abs(vthetaLimit)),
    };
}

struct BlockingControlInput {
    Pose2D targetInRobot{};
    double desiredHeadingErrorRad = 0.0;
    double distToTarget = 0.0;
    double distTolerance = 0.12;
    double thetaTolerance = 0.25;
    double positionGain = 1.60;
    double orientationGain = 2.00;
    double vxLimit = 0.80;
    double vxMinLimit = -0.50;
    double vyLimit = 0.50;
    double vthetaLimit = 1.00;
};

inline VelocityCommand computeBlockingVelocity(const BlockingControlInput &in)
{
    if (in.distToTarget < in.distTolerance &&
        std::abs(in.desiredHeadingErrorRad) < in.thetaTolerance) {
        return {0.0, 0.0, 0.0};
    }

    VelocityCommand cmd{};
    cmd.vx = in.targetInRobot.x * in.positionGain;
    cmd.vy = in.targetInRobot.y * in.positionGain;
    cmd.vtheta = in.desiredHeadingErrorRad * in.orientationGain;

    return clampVelocityToRobotLimits(
        cmd,
        std::abs(in.vxLimit),
        -std::min(std::abs(in.vxLimit), std::abs(in.vxMinLimit)),
        in.vyLimit,
        in.vthetaLimit);
}

struct BlockShotControlInput {
    Pose2D targetInRobot{};
    double ballYawInRobot = 0.0;
    double targetTimeSec = 1.0;
    bool forwardInterceptActive = false;
    bool frontIntercept = false;

    double positionGain = 1.90;
    double reactionMarginSec = 0.05;
    double targetTolerance = 0.08;
    double vxLimit = 0.70;
    double vxMinLimit = -0.50;
    double vyLimit = 0.50;
    double vthetaLimit = 1.00;

    double urgentTimeSec = 0.60;
    double urgentLateralError = 0.15;
    double urgentVxLimit = 0.40;
    double urgentVyLimit = 0.50;
    double urgentVthetaLimit = 0.0;

    // Odometry-measured lateral velocity in robot frame (m/s) for momentum-aware braking.
    double measuredVy = 0.0;
    double lateralBrakingTimeSec = 0.22;
    // Optional short-step urgent vy scale (< shortStepThresholdM) for precision shin placement.
    double shortStepVyScale = 1.0;
    double shortStepThresholdM = 0.22;
};

struct BlockShotControlOutput {
    VelocityCommand cmd{};
    bool urgentOverride = false;
    bool reachedTarget = false;
};

inline BlockShotControlOutput computeBlockShotVelocity(const BlockShotControlInput &in)
{
    BlockShotControlOutput out{};
    const double dist = std::hypot(in.targetInRobot.x, in.targetInRobot.y);
    const double safeVxMax = std::abs(in.vxLimit);
    const double safeVxMin = -std::min(safeVxMax, std::abs(in.vxMinLimit));
    const double safeVyMax = std::abs(in.vyLimit);
    const double safeVthetaMax = std::abs(in.vthetaLimit);

    if (dist < in.targetTolerance) {
        out.reachedTarget = true;
        out.cmd = {
            0.0,
            0.0,
            std::clamp(2.0 * in.ballYawInRobot, -safeVthetaMax, safeVthetaMax),
        };
        return out;
    }

    double vx = std::clamp(in.positionGain * in.targetInRobot.x, safeVxMin, safeVxMax);
    double vy = std::clamp(in.positionGain * in.targetInRobot.y, -safeVyMax, safeVyMax);
    double vtheta = std::clamp(2.0 * in.ballYawInRobot, -safeVthetaMax, safeVthetaMax);

    const double availableTime = std::max(0.01, in.targetTimeSec - std::max(0.0, in.reactionMarginSec));

    // Deadline saturation on X during forward/front interception.
    if (in.forwardInterceptActive && std::abs(in.targetInRobot.x) >= in.targetTolerance) {
        if (in.frontIntercept || std::abs(in.targetInRobot.x) / availableTime > std::abs(vx)) {
            vx = in.targetInRobot.x >= 0.0 ? safeVxMax : safeVxMin;
        }
    }

    // Deadline saturation on Y whenever proportional lateral velocity won't arrive in time.
    if (std::abs(in.targetInRobot.y) >= in.targetTolerance &&
        std::abs(in.targetInRobot.y) / availableTime > std::abs(vy)) {
        vy = std::copysign(safeVyMax, in.targetInRobot.y);
    }

    // Urgent lateral override: prioritize pure lateral (or diagonal forward-cutoff)
    // translation over body turning whenever lateral demand is high or arrival is imminent.
    const bool lateralTimeUrgent =
        in.urgentTimeSec > 1e-4 && in.targetTimeSec <= in.urgentTimeSec;
    const bool lateralDemandHigh =
        safeVyMax > 1e-3 && (std::abs(in.targetInRobot.y) / availableTime) >= 0.65 * safeVyMax;
    if ((lateralTimeUrgent || lateralDemandHigh) &&
        std::abs(in.targetInRobot.y) >= in.urgentLateralError) {
        out.urgentOverride = true;
        // Preserve full forward vx during diagonal forward cut-offs so the keeper narrows the angle.
        if (!(in.forwardInterceptActive && in.targetInRobot.x > 0.15)) {
            const double uVxMax = std::min(safeVxMax, std::abs(in.urgentVxLimit));
            const double uVxMin = -std::min(uVxMax, std::abs(in.vxMinLimit));
            vx = std::clamp(vx, uVxMin, uVxMax);
        }
        const double uVyMax = std::min(safeVyMax, std::abs(in.urgentVyLimit));
        const double stepScale = (std::abs(in.targetInRobot.y) < in.shortStepThresholdM)
            ? std::clamp(in.shortStepVyScale, 0.2, 1.0)
            : 1.0;
        vy = std::copysign(stepScale * uVyMax, in.targetInRobot.y);
        const double uVt = std::min(safeVthetaMax, std::abs(in.urgentVthetaLimit));
        vtheta = std::clamp(vtheta, -uVt, uVt);
    }

    // Momentum-aware lateral stopping-distance brake:
    // Preserves full urgentVyLimit when starting from rest (overcoming RL walk deadband),
    // but zeroes vy once the robot is already translating toward targetInRobot.y within its
    // lateral coasting distance (~0.22 s * |measuredVy|) so it plants cleanly without
    // overshooting across the ball ray and oscillating.
    const double yErr = in.targetInRobot.y;
    const bool movingTowardTarget =
        std::isfinite(in.measuredVy) &&
        (yErr * in.measuredVy > 0.0) &&
        std::abs(in.measuredVy) > 0.15;
    const double stoppingDist = std::abs(in.measuredVy) * std::max(0.0, in.lateralBrakingTimeSec);
    if (movingTowardTarget && std::abs(yErr) <= stoppingDist) {
        vy = 0.0;
    }

    out.cmd = clampVelocityToRobotLimits({vx, vy, vtheta}, safeVxMax, safeVxMin, safeVyMax, safeVthetaMax);
    return out;
}

inline Point2D clampDefensiveChaseTarget(const Point2D &targetField,
                                         const FieldDimensions &field,
                                         double maxDepthFromGoalline,
                                         double lateralMargin)
{
    const double ownGoalX = -field.length / 2.0;
    const double maxDepth = std::clamp(maxDepthFromGoalline, 0.4, std::max(0.4, field.penaltyAreaLength));
    const double clampedX = std::clamp(targetField.x, ownGoalX + 0.20, ownGoalX + maxDepth);
    const double latLimit = std::max(0.2, field.goalWidth / 2.0 + std::max(0.0, lateralMargin));
    const double clampedY = std::clamp(targetField.y, -latLimit, latLimit);
    return {clampedX, clampedY};
}

inline VelocityCommand applyGoalkeeperObstacleRepulsion(
    const VelocityCommand &cmd,
    const Pose2D &robotPose,
    const std::vector<Point2D> &robotsField,
    const FieldDimensions &field,
    double minClearance = 0.62,
    double vxMax = 0.80,
    double vxMin = -0.50,
    double vyLimit = 0.80,
    double vthetaLimit = 1.00)
{
    if (robotsField.empty() || minClearance <= 0.10) {
        return cmd;
    }
    const double c = std::cos(robotPose.theta);
    const double s = std::sin(robotPose.theta);
    VelocityCommand out = cmd;
    const double ownGoalSafeX = -field.length / 2.0 + 0.36;

    for (const auto &r : robotsField) {
        if (!std::isfinite(r.x) || !std::isfinite(r.y)) continue;
        const double dxW = r.x - robotPose.x;
        const double dyW = r.y - robotPose.y;
        const double dist = std::hypot(dxW, dyW);
        if (dist < 1e-4 || dist >= minClearance) continue;

        // Obstacle vector in robot frame
        const double rx = c * dxW + s * dyW;
        const double ry = -s * dxW + c * dyW;
        const double ux = rx / dist;
        const double uy = ry / dist;

        const double inward = out.vx * ux + out.vy * uy;
        const double weight = std::clamp((minClearance - dist) / minClearance, 0.0, 1.0);
        if (inward > 0.0) {
            // Cancel component moving directly into the obstacle
            out.vx -= inward * ux;
            out.vy -= inward * uy;
            // Redirect a fraction tangentially so the goalkeeper glides around the robot
            const double tx1 = -uy;
            const double ty1 = ux;
            const double dotT = out.vx * tx1 + out.vy * ty1;
            const double signT = (dotT >= 0.0) ? 1.0 : -1.0;
            out.vx += signT * tx1 * (0.28 * weight);
            out.vy += signT * ty1 * (0.28 * weight);
        }
        if (dist < 0.78 * minClearance) {
            const double push = 0.45 * weight;
            out.vx -= push * ux;
            out.vy -= push * uy;
        }
    }

    // Never push the goalkeeper backward into its own goal net
    const double worldVx = c * out.vx - s * out.vy;
    if (robotPose.x <= ownGoalSafeX && worldVx < 0.0) {
        const double worldVy = s * out.vx + c * out.vy;
        out.vx = s * worldVy;
        out.vy = c * worldVy;
    }

    return clampVelocityToRobotLimits(out, vxMax, vxMin, vyLimit, vthetaLimit);
}

inline std::string resolveEffectiveKickType(const std::string &requestedType,
                                            bool visualKickAvailable,
                                            std::string *fallbackReason = nullptr)
{
    if (requestedType == "visual") {
        if (visualKickAvailable) {
            if (fallbackReason) *fallbackReason = "";
            return "visual";
        }
        if (fallbackReason) *fallbackReason = "visual_kick_unavailable_fallback_default";
        return "default";
    }
    if (fallbackReason) *fallbackReason = "";
    return "default";
}

} // namespace goalkeeper
