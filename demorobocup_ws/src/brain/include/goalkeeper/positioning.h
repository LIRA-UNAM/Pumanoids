#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "goalkeeper/perception.h"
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

    // Optional front-robot sightline unmasking (peek around screen robots)
    std::vector<Point2D> blockingRobots;
    double sightlinePeekOffset = 0.32;
    double sightlineMaxPeekOffset = 0.65;
    double sightlineOccluderRadius = 0.32;

    // Optional decaying last-known-ball guard bias while searching (Find)
    bool hasLastKnownBall = false;
    Point lastKnownBallField{0.0, 0.0, 0.0};
    double lastKnownBallBlend = 0.0;
};

struct BlockingPoseResult {
    Pose2D targetPose{};
    double desiredHeadingErrorRad = 0.0; // desired facing yaw error in robot frame
    double blockLineX = 0.0;
    bool usedBisector = false;
    bool centeredFallback = false;
    bool sightlinePeekApplied = false;
    double sightlinePeekDeltaY = 0.0;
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
        out.centeredFallback = true;
        // When ball is temporarily lost (Find), smoothly decay from the last-known
        // threat side toward center instead of abruptly abandoning the near post.
        const double blend = std::clamp(in.lastKnownBallBlend, 0.0, 1.0);
        if (!in.ballReliable &&
            in.hasLastKnownBall &&
            blend > 1e-3 &&
            std::isfinite(in.lastKnownBallField.x) &&
            std::isfinite(in.lastKnownBallField.y) &&
            in.lastKnownBallField.x > blockLineX + 0.05) {
            const double goalHalfW = std::max(0.1, in.field.goalWidth / 2.0);
            const double dxL = ownGoalX - in.lastKnownBallField.x;
            const double dyL = +goalHalfW - in.lastKnownBallField.y;
            const double dxR = ownGoalX - in.lastKnownBallField.x;
            const double dyR = -goalHalfW - in.lastKnownBallField.y;
            const double lenL = std::hypot(dxL, dyL);
            const double lenR = std::hypot(dxR, dyR);
            double memY = 0.0;
            if (lenL > 1e-6 && lenR > 1e-6) {
                const double bx = dxL / lenL + dxR / lenR;
                const double by = dyL / lenL + dyR / lenR;
                if (bx < -1e-6) {
                    memY = in.lastKnownBallField.y + ((blockLineX - in.lastKnownBallField.x) / bx) * by;
                }
            }
            out.targetPose.y = std::clamp(memY * blend, -lateralLimit, lateralLimit);
            const double rawH = std::atan2(
                in.lastKnownBallField.y - in.robotPose.y,
                in.lastKnownBallField.x - in.robotPose.x);
            out.targetPose.theta = std::clamp(toPInPI(rawH) * blend, -0.70, 0.70);
        }
        out.desiredHeadingErrorRad = toPInPI(out.targetPose.theta - in.robotPose.theta);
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

    // Sightline unmasking: if a teammate or opponent stands directly on the ray
    // between our blocking pose and the ball, pick the smallest lateral peek (up to
    // sightlineMaxPeekOffset, clamped inside the goal mouth) that clears the screen robot.
    if (!in.blockingRobots.empty() && safeBallX > blockLineX + 0.50 && in.sightlinePeekOffset > 0.05) {
        const Point2D ballPt{safeBallX, safeBallY};
        const double baseY = out.targetPose.y;
        const bool baseBlocked = isSegmentOccludedByAnyRobot(
            {blockLineX, baseY}, ballPt, in.blockingRobots, in.sightlineOccluderRadius, 0.35, 3.20, 0.28);
        if (baseBlocked) {
            const double minPeek = std::clamp(in.sightlinePeekOffset, 0.15, 0.50);
            const double maxPeek = std::clamp(
                std::max(minPeek, in.sightlineMaxPeekOffset), minPeek, 0.72);
            const double midPeek = 0.5 * (minPeek + maxPeek);
            const double peekSteps[3] = {minPeek, midPeek, maxPeek};

            bool foundClear = false;
            double chosenY = baseY;
            double bestFallbackY = baseY;
            double bestFallbackClr = -1.0;

            for (double peek : peekSteps) {
                const double candPlus = std::clamp(baseY + peek, -lateralLimit, lateralLimit);
                const double candMinus = std::clamp(baseY - peek, -lateralLimit, lateralLimit);
                const double clrPlus = minRobotClearanceToSegment(
                    {blockLineX, candPlus}, ballPt, in.blockingRobots, 0.35, 3.20, 0.28);
                const double clrMinus = minRobotClearanceToSegment(
                    {blockLineX, candMinus}, ballPt, in.blockingRobots, 0.35, 3.20, 0.28);
                const bool plusClear = !std::isfinite(clrPlus) || clrPlus > in.sightlineOccluderRadius;
                const bool minusClear = !std::isfinite(clrMinus) || clrMinus > in.sightlineOccluderRadius;

                const double cP = std::isfinite(clrPlus) ? clrPlus : 99.0;
                const double cM = std::isfinite(clrMinus) ? clrMinus : 99.0;
                if (cP > bestFallbackClr) {
                    bestFallbackClr = cP;
                    bestFallbackY = candPlus;
                }
                if (cM > bestFallbackClr) {
                    bestFallbackClr = cM;
                    bestFallbackY = candMinus;
                }

                if (plusClear && !minusClear) {
                    chosenY = candPlus;
                    foundClear = true;
                    break;
                } else if (minusClear && !plusClear) {
                    chosenY = candMinus;
                    foundClear = true;
                    break;
                } else if (plusClear && minusClear) {
                    const double costPlus = std::abs(candPlus) + 0.35 * std::abs(candPlus - in.robotPose.y);
                    const double costMinus = std::abs(candMinus) + 0.35 * std::abs(candMinus - in.robotPose.y);
                    chosenY = (costPlus <= costMinus) ? candPlus : candMinus;
                    foundClear = true;
                    break;
                }
            }
            if (!foundClear) {
                chosenY = bestFallbackY;
            }
            if (std::abs(chosenY - baseY) > 0.04) {
                out.targetPose.y = chosenY;
                out.sightlinePeekApplied = true;
                out.sightlinePeekDeltaY = chosenY - baseY;
            }
        }
    }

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
