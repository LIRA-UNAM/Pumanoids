#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "goalkeeper/prediction.h"
#include "../types.h"

namespace goalkeeper {

struct ClaimBallInput {
    FieldDimensions field{};
    bool ballDetected = false;
    double ballRange = std::numeric_limits<double>::infinity();
    Point ballField{};
    double myCost = std::numeric_limits<double>::infinity();

    double maxBallRange = 2.60;
    double maxCost = 5.0;
    double extraDepth = 0.50;
    double lateralMargin = 0.70;
};

inline bool canGoalkeeperClaimBall(const ClaimBallInput &in)
{
    if (!in.ballDetected) return false;
    if (!std::isfinite(in.ballRange) || in.ballRange < 0.0 || in.ballRange > in.maxBallRange) {
        return false;
    }
    if (!std::isfinite(in.ballField.x) || !std::isfinite(in.ballField.y)) return false;
    if (!std::isfinite(in.myCost) || in.myCost > in.maxCost) return false;

    const double ownGoalX = -in.field.length / 2.0;
    const double minX = ownGoalX - 0.25;
    const double maxX = ownGoalX + in.field.penaltyAreaLength + std::max(0.0, in.extraDepth);
    const double maxAbsY = in.field.penaltyAreaWidth / 2.0 + std::max(0.0, in.lateralMargin);

    return in.ballField.x >= minX &&
           in.ballField.x <= maxX &&
           std::abs(in.ballField.y) <= maxAbsY;
}

struct TeammateBallCandidate {
    int playerId = 0;
    bool isAlive = false;
    bool ballDetected = false;
    bool ballLocationKnown = false;
    double ballConfidence = 0.0;
    double ballRange = std::numeric_limits<double>::infinity();
    double observationAgeMsec = std::numeric_limits<double>::infinity();
    Point ballPosToField{};
};

struct TeammateBallFilterConfig {
    Pose2D selfPose{};
    FieldDimensions field{};
    bool fieldFilterReady = false;
    bool rejectOutsideField = true;
    bool rejectBehindOwnGoal = true;
    double fieldMargin = 0.15;
    double ownGoalBackMargin = 0.10;

    bool useLocationKnown = true;
    double maxObservationAgeMsec = 500.0;
    double minConfidence = 65.0;
    double localProximityThreshold = 1.50;
    // When the goalkeeper has no direct local ball sight (e.g. occluded by a robot
    // standing in front), accept close teammate reports down to blindProximityFloor
    // instead of discarding balls inside the penalty box.
    bool bypassProximityWhenLocalUnknown = false;
    double blindProximityFloor = 0.25;

    bool continuityFilterEnabled = true;
    bool hasPreviousTmBall = false;
    Point previousTmBallField{};
    double previousTmBallAgeMsec = std::numeric_limits<double>::infinity();
    double maxSampleJump = 0.80;
    bool dynamicJumpFilterEnabled = true;
    double maxBallSpeed = 8.0;
    double jumpMargin = 0.08;
};

struct TeammateBallSelection {
    bool found = false;
    int providerId = 0;
    Point ballPosToField{};
    double observationAgeMsec = std::numeric_limits<double>::infinity();
    double confidence = 0.0;
    bool fromDirectDetection = false;

    int rejectedConfidenceCount = 0;
    double lastRejectedConfidence = 0.0;
    int lastRejectedConfidencePlayerId = 0;

    int rejectedJumpCount = 0;
    double lastJumpDistance = 0.0;
    double lastJumpAllowed = 0.0;
    Point lastRejectedJumpPoint{};
    int lastRejectedJumpPlayerId = 0;
};

inline TeammateBallSelection selectGoalkeeperTeammateBall(
    const std::vector<TeammateBallCandidate> &candidates,
    const TeammateBallFilterConfig &cfg)
{
    TeammateBallSelection out{};
    const double halfLen = cfg.field.length / 2.0;
    const double halfWid = cfg.field.width / 2.0;
    const double ownGoalX = -halfLen;

    const bool checkJump =
        cfg.continuityFilterEnabled &&
        cfg.hasPreviousTmBall &&
        std::isfinite(cfg.previousTmBallAgeMsec) &&
        cfg.previousTmBallAgeMsec >= 0.0 &&
        cfg.previousTmBallAgeMsec <= 250.0;

    int bestPriority = 99;
    double bestAge = std::numeric_limits<double>::infinity();
    double bestRange = std::numeric_limits<double>::infinity();

    for (const auto &c : candidates) {
        if (!c.isAlive) continue;
        if (!std::isfinite(c.ballPosToField.x) || !std::isfinite(c.ballPosToField.y)) continue;
        if (!std::isfinite(c.observationAgeMsec) || c.observationAgeMsec > cfg.maxObservationAgeMsec) {
            continue;
        }

        int priority = 99;
        if (c.ballDetected) {
            priority = 0;
        } else if (cfg.useLocationKnown && c.ballLocationKnown) {
            priority = 1;
        } else {
            continue;
        }

        if (c.ballConfidence < cfg.minConfidence) {
            ++out.rejectedConfidenceCount;
            out.lastRejectedConfidence = c.ballConfidence;
            out.lastRejectedConfidencePlayerId = c.playerId;
            continue;
        }

        if (cfg.rejectOutsideField && cfg.fieldFilterReady) {
            if (std::abs(c.ballPosToField.x) > halfLen + cfg.fieldMargin ||
                std::abs(c.ballPosToField.y) > halfWid + cfg.fieldMargin) {
                continue;
            }
        }
        if (cfg.rejectBehindOwnGoal && cfg.fieldFilterReady) {
            if (c.ballPosToField.x < ownGoalX - cfg.ownGoalBackMargin) {
                continue;
            }
        }

        const double distToSelf = std::hypot(
            c.ballPosToField.x - cfg.selfPose.x,
            c.ballPosToField.y - cfg.selfPose.y);
        const double effectiveProximity = cfg.bypassProximityWhenLocalUnknown
            ? std::min(cfg.localProximityThreshold, std::max(0.0, cfg.blindProximityFloor))
            : cfg.localProximityThreshold;
        if (distToSelf <= effectiveProximity) {
            continue;
        }

        if (checkJump) {
            const double jump = std::hypot(
                c.ballPosToField.x - cfg.previousTmBallField.x,
                c.ballPosToField.y - cfg.previousTmBallField.y);
            const double allowed = computeAllowedSampleJump(
                cfg.previousTmBallAgeMsec / 1000.0,
                cfg.maxSampleJump,
                cfg.dynamicJumpFilterEnabled,
                cfg.maxBallSpeed,
                cfg.jumpMargin);
            if (jump > allowed) {
                ++out.rejectedJumpCount;
                out.lastJumpDistance = jump;
                out.lastJumpAllowed = allowed;
                out.lastRejectedJumpPoint = c.ballPosToField;
                out.lastRejectedJumpPlayerId = c.playerId;
                continue;
            }
        }

        const bool better =
            (priority < bestPriority) ||
            (priority == bestPriority && c.observationAgeMsec < bestAge - 1e-3) ||
            (priority == bestPriority && std::abs(c.observationAgeMsec - bestAge) <= 1e-3 &&
             c.ballRange < bestRange);
        if (better) {
            bestPriority = priority;
            bestAge = c.observationAgeMsec;
            bestRange = c.ballRange;
            out.found = true;
            out.providerId = c.playerId;
            out.ballPosToField = c.ballPosToField;
            out.observationAgeMsec = c.observationAgeMsec;
            out.confidence = c.ballConfidence;
            out.fromDirectDetection = (priority == 0);
        }
    }
    return out;
}

} // namespace goalkeeper
