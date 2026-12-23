#pragma once

#include <algorithm>
#include <cmath>

#include "../types.h"
#include "utils/math.h"

namespace goalkeeper {

struct BlockingPoseInput {
    FieldDimensions field{};
    Pose2D robotPose{};
    Point ballField{0.0, 0.0, 0.0};
    bool ballReliable = false;
    bool forceCentered = false; // true during Find / Recover
    double distToGoalline = 0.50;
    bool limitToGoalMouth = true;
    double lateralMargin = 0.20;
};

struct BlockingPoseResult {
    Pose2D targetPose{};
    double desiredHeadingErrorRad = 0.0; // desired facing yaw error in robot frame
    double blockLineX = 0.0;
    bool usedBisector = false;
    bool centeredFallback = false;
};

inline double computeBlockLineX(const FieldDimensions &field, double distToGoalline)
{
    const double ownGoalX = -field.length / 2.0;
    const double maxDist = std::max(0.40, field.goalAreaLength - 0.15);
    const double safeDist = std::clamp(distToGoalline, 0.30, maxDist);
    return ownGoalX + safeDist;
}

inline double computeGoalLateralLimit(const FieldDimensions &field,
                                      bool limitToGoalMouth,
                                      double lateralMargin)
{
    if (limitToGoalMouth) {
        return std::max(0.1, field.goalWidth / 2.0 + std::max(0.0, lateralMargin));
    }
    return std::max(0.1, field.penaltyAreaWidth / 2.0);
}

inline Pose2D computeReadyPose(const FieldDimensions &field, double distToGoalline)
{
    const double x = computeBlockLineX(field, distToGoalline);
    return Pose2D{x, 0.0, 0.0};
}

inline BlockingPoseResult computeBlockingPose(const BlockingPoseInput &in)
{
    BlockingPoseResult out{};
    const double ownGoalX = -in.field.length / 2.0;
    const double blockLineX = computeBlockLineX(in.field, in.distToGoalline);
    out.blockLineX = blockLineX;
    out.targetPose.x = blockLineX;

    const double lateralLimit = computeGoalLateralLimit(
        in.field, in.limitToGoalMouth, in.lateralMargin);

    const bool ballFinite =
        std::isfinite(in.ballField.x) && std::isfinite(in.ballField.y);
    if (in.forceCentered || !in.ballReliable || !ballFinite) {
        out.targetPose.y = 0.0;
        out.targetPose.theta = 0.0;
        out.desiredHeadingErrorRad = toPInPI(0.0 - in.robotPose.theta);
        out.centeredFallback = true;
        return out;
    }

    const double safeBallX = in.ballField.x;
    const double safeBallY = in.ballField.y;
    const double goalHalfWidth = std::max(0.1, in.field.goalWidth / 2.0);

    // If ball is behind or right on the defensive line, guard the nearest post
    // and face forward into the field instead of turning into our own goal.
    if (safeBallX <= blockLineX + 0.05) {
        const double postY = std::clamp(safeBallY, -goalHalfWidth, goalHalfWidth);
        out.targetPose.y = std::clamp(postY, -lateralLimit, lateralLimit);
        out.targetPose.theta = 0.0;
        out.desiredHeadingErrorRad = toPInPI(0.0 - in.robotPose.theta);
        return out;
    }

    // Internal angle bisector between rays from ball to left post and right post.
    const double dxL = ownGoalX - safeBallX;
    const double dyL = +goalHalfWidth - safeBallY;
    const double lenL = std::hypot(dxL, dyL);

    const double dxR = ownGoalX - safeBallX;
    const double dyR = -goalHalfWidth - safeBallY;
    const double lenR = std::hypot(dxR, dyR);

    double targetY = 0.0;
    if (lenL > 1e-6 && lenR > 1e-6) {
        const double bx = dxL / lenL + dxR / lenR;
        const double by = dyL / lenL + dyR / lenR;
        if (bx < -1e-6) {
            const double t = (blockLineX - safeBallX) / bx;
            targetY = safeBallY + t * by;
            out.usedBisector = true;
        }
    }

    if (!out.usedBisector) {
        const double ballDepth = std::max(0.05, safeBallX - ownGoalX);
        const double safeDist = blockLineX - ownGoalX;
        targetY = safeBallY * (safeDist / ballDepth);
    }

    out.targetPose.y = std::clamp(targetY, -lateralLimit, lateralLimit);

    // Face the ball while keeping heading constrained to the forward hemisphere
    // so the goalkeeper never turns its back to the field.
    const double rawBallHeading = std::atan2(
        safeBallY - in.robotPose.y, safeBallX - in.robotPose.x);
    const double clampedHeading = std::clamp(toPInPI(rawBallHeading), -1.35, 1.35);
    out.targetPose.theta = clampedHeading;
    out.desiredHeadingErrorRad = toPInPI(clampedHeading - in.robotPose.theta);
    return out;
}

} // namespace goalkeeper
