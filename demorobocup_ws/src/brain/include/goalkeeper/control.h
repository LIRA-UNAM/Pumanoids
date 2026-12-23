#pragma once

#include <algorithm>
#include <cmath>
#include <string>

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

    // Urgent lateral override: prioritize pure lateral coverage over turning/forward drift.
    if (in.urgentTimeSec > 1e-4 &&
        in.targetTimeSec <= in.urgentTimeSec &&
        std::abs(in.targetInRobot.y) >= in.urgentLateralError) {
        out.urgentOverride = true;
        const double uVxMax = std::min(safeVxMax, std::abs(in.urgentVxLimit));
        const double uVxMin = -std::min(uVxMax, std::abs(in.vxMinLimit));
        vx = std::clamp(vx, uVxMin, uVxMax);
        vy = std::copysign(std::min(safeVyMax, std::abs(in.urgentVyLimit)), in.targetInRobot.y);
        const double uVt = std::min(safeVthetaMax, std::abs(in.urgentVthetaLimit));
        vtheta = std::clamp(vtheta, -uVt, uVt);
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
