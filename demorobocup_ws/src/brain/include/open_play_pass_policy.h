#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace open_play_pass_policy {

enum class Action {
    Shoot = 0,
    Pass = 1,
    Dribble = 2,
};

struct Point {
    double x = 0.0;
    double y = 0.0;
};

struct Field {
    double length = 14.0;
    double width = 9.0;
    double goalWidth = 2.6;
    double penaltyAreaLength = 2.0;
};

struct TeammateCandidate {
    int id = 0;
    Point pose{};
    bool isAlive = false;
    bool isStriker = false;
    double ageMs = 0.0;
};

struct Config {
    bool enabled = true;
    double minPassDistance = 1.6;
    double maxPassDistance = 6.0;
    double minForwardGain = 0.4;
    double shotBlockCorridorWidth = 0.65;
    double shotBlockExitCorridorWidth = 0.85;
    double shotBlockMaxDistance = 4.5;
    double minPassLaneClearance = 0.65;
    double passLaneExitClearance = 0.48;
    double hardAbortLaneClearance = 0.35;
    double minReceiverOpponentClearance = 0.75;
    double directShotClearRange = 3.2;
    double directShotExitRange = 3.8;
    double badAngleThresholdRad = 0.35;
    double minAngleAdvantageRad = 0.12;
    double minScoreThreshold = 1.15;
    double leadDistance = 0.35;
    double holdHysteresisBonus = 0.35;
    double fieldMargin = 0.60;
    double maxTeammateAgeMs = 2000.0;
    double maxBackwardWhenBlocked = 1.5;
    // Anti-loop & expanded tactical triggers (Phase 2)
    double kickerPressureRadius = 0.90;
    double midfieldProgressionRange = 5.0;
    double alignmentCostWeight = 0.35;
    double commitDurationMs = 1300.0;
    double commitMaxBallRange = 0.85;
    double bounceBackCooldownMs = 3500.0;
    double bounceBackPenalty = 1.6;
    double wallPassMinForwardGain = 1.5;
    int maxPassChainWithoutProgress = 2;
    bool enableDribbleFallback = true;
    double stanceBackoff = 0.40;
    double minStanceClearance = 0.42;
};

struct Context {
    Field field{};
    Config config{};
    Point ball{};
    Point kickerPose{};
    int kickerId = 0;
    int currentReceiverId = 0;
    double directShotDir = 0.0;
    double directGoalAngleSpan = 0.0;
    std::vector<TeammateCandidate> teammates;
    std::vector<Point> opponents;
    // Extended tactical & anti-loop state (default-initialized for backward compatibility)
    bool isDefensing = false;
    double robotBallAngleToField = 0.0;
    bool hasRobotBallAngle = false;
    double ballRange = 10.0;
    bool prevShotBlocked = false;
    Action prevAction = Action::Shoot;
    double timeSinceCommitMs = 1e9;
    double prevDribbleSide = 0.0;
    double preferredAvoidanceSide = 0.0;
    int lastPasserId = 0;
    double msSinceLastPassReceived = 1e9;
    int passChainCount = 0;
};

struct Decision {
    bool shouldPass = false;
    Action action = Action::Shoot;
    int receiverId = 0;
    Point target{};
    double passDir = 0.0;
    double dribbleDir = 0.0;
    double dribbleSide = 0.0;
    double recommendedPassSpeed = 0.90;
    int recommendedKickMsec = 900;
    double score = 0.0;
    bool shotBlocked = false;
    bool underPressure = false;
    bool commitmentHeld = false;
    const char *reason = "disabled";
};

inline Point operator+(const Point &lhs, const Point &rhs)
{
    return {lhs.x + rhs.x, lhs.y + rhs.y};
}

inline Point operator-(const Point &lhs, const Point &rhs)
{
    return {lhs.x - rhs.x, lhs.y - rhs.y};
}

inline Point operator*(const Point &p, double scale)
{
    return {p.x * scale, p.y * scale};
}

inline double norm(const Point &p)
{
    return std::hypot(p.x, p.y);
}

inline double normalizeAngle(double a)
{
    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    return std::remainder(a, kTwoPi);
}

inline double angleDiffAbs(double a, double b)
{
    return std::fabs(normalizeAngle(a - b));
}

inline Point normalizedOr(const Point &p, const Point &fallback = {1.0, 0.0})
{
    const double len = norm(p);
    if (!std::isfinite(len) || len < 1e-6) return fallback;
    return p * (1.0 / len);
}

inline bool isFinitePoint(const Point &p)
{
    return std::isfinite(p.x) && std::isfinite(p.y);
}

inline Point clampInsideField(Point p, const Field &field, double margin)
{
    const double safeMargin = std::max(0.0, margin);
    const double xLim = std::max(0.0, field.length / 2.0 - safeMargin);
    const double yLim = std::max(0.0, field.width / 2.0 - safeMargin);
    p.x = std::clamp(p.x, -xLim, xLim);
    p.y = std::clamp(p.y, -yLim, yLim);
    return p;
}

inline double pointSegmentDistance(const Point &p, const Point &a, const Point &b)
{
    const Point seg = b - a;
    const double lenSq = seg.x * seg.x + seg.y * seg.y;
    if (lenSq < 1e-9) return norm(p - a);
    const Point rel = p - a;
    const double t = std::clamp((rel.x * seg.x + rel.y * seg.y) / lenSq, 0.0, 1.0);
    return norm(p - (a + seg * t));
}

inline double nearestOpponentDistance(const Point &p, const std::vector<Point> &opponents)
{
    double best = 4.0;
    for (const auto &opp : opponents) {
        if (!isFinitePoint(opp)) continue;
        best = std::min(best, norm(p - opp));
    }
    return best;
}

inline double passLaneClearance(const Point &start, const Point &end,
                                const std::vector<Point> &opponents)
{
    const Point seg = end - start;
    const double segLen = norm(seg);
    // Start lane check slightly past the ball (0.35 m along pass direction) so an
    // opponent pressing from behind/side does not falsely block a pass away from them.
    const Point laneStart = segLen > 0.6
        ? (start + seg * (std::min(0.35, segLen * 0.25) / segLen))
        : start;
    double best = 4.0;
    for (const auto &opp : opponents) {
        if (!isFinitePoint(opp)) continue;
        if (segLen > 1e-6) {
            const double along =
                ((opp.x - start.x) * seg.x + (opp.y - start.y) * seg.y) / segLen;
            if (along <= 0.0) continue; // behind the ball; stance clearance is checked separately
        }
        best = std::min(best, pointSegmentDistance(opp, laneStart, end));
    }
    return best;
}

inline double goalAngleSpanFrom(const Point &p, const Field &field)
{
    const double goalX = field.length / 2.0;
    const double halfGoal = std::max(0.2, field.goalWidth / 2.0);
    const double leftAngle = std::atan2(halfGoal - p.y, goalX - p.x);
    const double rightAngle = std::atan2(-halfGoal - p.y, goalX - p.x);
    constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
    double diff = std::fmod(std::fabs(leftAngle - rightAngle), kTwoPi);
    if (diff > 3.14159265358979323846) diff = kTwoPi - diff;
    return std::max(0.0, diff);
}

inline bool isShotLaneBlocked(const Point &origin, const Field &field,
                              const std::vector<Point> &opponents,
                              double corridorWidth, double maxDistance)
{
    const Point goalCenter{field.length / 2.0, 0.0};
    const Point toGoal = goalCenter - origin;
    const double distToGoal = norm(toGoal);
    if (!std::isfinite(distToGoal) || distToGoal < 0.25) return false;
    const Point dir = toGoal * (1.0 / distToGoal);
    const double checkLen = std::min(distToGoal, std::max(0.5, maxDistance));
    const double halfCorridor = std::max(0.1, corridorWidth);

    for (const auto &opp : opponents) {
        if (!isFinitePoint(opp)) continue;
        const Point rel = opp - origin;
        const double along = rel.x * dir.x + rel.y * dir.y;
        if (along <= 0.20 || along >= checkLen) continue;
        const double lateral = std::fabs(-dir.y * rel.x + dir.x * rel.y);
        if (lateral < halfCorridor) {
            return true;
        }
    }
    return false;
}

inline double passSpeedForDistance(double passDist)
{
    if (!std::isfinite(passDist)) return 0.90;
    // Scale smoothly from 0.65 m/s (1.6 m short pass) to 1.15 m/s (5.5+ m long pass)
    const double alpha = std::clamp((passDist - 1.6) / 3.9, 0.0, 1.0);
    return 0.65 + 0.50 * alpha;
}

inline double stancePointClearance(
    const Point &ball,
    double kickDirRad,
    const std::vector<Point> &opponents,
    double stanceBackoff = 0.40)
{
    const double back = std::max(0.15, stanceBackoff);
    const Point stance{
        ball.x - back * std::cos(kickDirRad),
        ball.y - back * std::sin(kickDirRad),
    };
    return nearestOpponentDistance(stance, opponents);
}

inline int passDurationMsForDistance(double passDist)
{
    if (!std::isfinite(passDist)) return 900;
    const double alpha = std::clamp((passDist - 1.6) / 3.9, 0.0, 1.0);
    return static_cast<int>(std::round(650.0 + 550.0 * alpha));
}

inline std::pair<double, double> chooseEvadeDribbleDirection(
    const Point &ball,
    double directShotDir,
    const Field &field,
    const std::vector<Point> &opponents,
    double preferredSide,
    double prevDribbleSide,
    double fieldMargin)
{
    constexpr double kEvadeOffsetRad = 0.72; // ~41 deg lateral cut around defender
    const double probeDist = 1.4;
    const double leftDir = normalizeAngle(directShotDir + kEvadeOffsetRad);
    const double rightDir = normalizeAngle(directShotDir - kEvadeOffsetRad);

    const Point leftEnd = clampInsideField(
        ball + Point{std::cos(leftDir), std::sin(leftDir)} * probeDist, field, fieldMargin);
    const Point rightEnd = clampInsideField(
        ball + Point{std::cos(rightDir), std::sin(rightDir)} * probeDist, field, fieldMargin);

    double leftScore =
        1.2 * std::min(passLaneClearance(ball, leftEnd, opponents), 2.5) +
        0.8 * std::min(nearestOpponentDistance(leftEnd, opponents), 2.5) +
        0.5 * std::min(stancePointClearance(ball, leftDir, opponents), 1.5) +
        0.4 * norm(leftEnd - ball) - 0.15 * std::fabs(leftEnd.y);
    double rightScore =
        1.2 * std::min(passLaneClearance(ball, rightEnd, opponents), 2.5) +
        0.8 * std::min(nearestOpponentDistance(rightEnd, opponents), 2.5) +
        0.5 * std::min(stancePointClearance(ball, rightDir, opponents), 1.5) +
        0.4 * norm(rightEnd - ball) - 0.15 * std::fabs(rightEnd.y);

    // Side hysteresis from previous dribble or path planner's avoidance side
    const double lockSide = std::fabs(prevDribbleSide) > 0.1
        ? prevDribbleSide
        : (std::fabs(preferredSide) > 0.1 ? preferredSide : 0.0);
    if (lockSide > 0.1) leftScore += 0.35;
    else if (lockSide < -0.1) rightScore += 0.35;

    if (leftScore >= rightScore) {
        return {1.0, std::atan2(leftEnd.y - ball.y, leftEnd.x - ball.x)};
    }
    return {-1.0, std::atan2(rightEnd.y - ball.y, rightEnd.x - ball.x)};
}

inline Decision evaluate(const Context &ctx)
{
    Decision out{};
    if (!ctx.config.enabled) {
        out.reason = "disabled";
        return out;
    }
    if (!isFinitePoint(ctx.ball) || !isFinitePoint(ctx.kickerPose) ||
        ctx.field.length <= 1.0 || ctx.field.width <= 1.0) {
        out.reason = "invalid_context";
        return out;
    }

    const Point oppGoal{ctx.field.length / 2.0, 0.0};
    const double ballDistToGoal = norm(oppGoal - ctx.ball);
    const double directSpan =
        std::isfinite(ctx.directGoalAngleSpan) && ctx.directGoalAngleSpan > 0.0
        ? ctx.directGoalAngleSpan
        : goalAngleSpanFrom(ctx.ball, ctx.field);

    // Layer 1: Schmitt trigger hysteresis on shotBlocked
    const double effectiveCorridorWidth = ctx.prevShotBlocked
        ? std::max(ctx.config.shotBlockCorridorWidth, ctx.config.shotBlockExitCorridorWidth)
        : ctx.config.shotBlockCorridorWidth;
    const double shootStanceClearance = stancePointClearance(
        ctx.ball, ctx.directShotDir, ctx.opponents, ctx.config.stanceBackoff);
    const bool shootStanceBlocked =
        ctx.config.minStanceClearance > 0.0 &&
        shootStanceClearance < ctx.config.minStanceClearance;
    const bool shotBlocked = isShotLaneBlocked(
        ctx.ball,
        ctx.field,
        ctx.opponents,
        effectiveCorridorWidth,
        ctx.config.shotBlockMaxDistance) || shootStanceBlocked;
    out.shotBlocked = shotBlocked;

    const double kickerNearestOpp = nearestOpponentDistance(ctx.kickerPose, ctx.opponents);
    const bool underPressure = kickerNearestOpp < ctx.config.kickerPressureRadius;
    out.underPressure = underPressure;

    // When defensing, only allow escape/outlet passes if under pressure or shot lane is blocked.
    if (ctx.isDefensing && !underPressure && !shotBlocked) {
        out.reason = "defensing_no_pressure";
        return out;
    }

    const bool inCommitWindow =
        ctx.ballRange <= ctx.config.commitMaxBallRange &&
        ctx.timeSinceCommitMs >= 0.0 &&
        ctx.timeSinceCommitMs < ctx.config.commitDurationMs;

    const bool badAngle = directSpan < ctx.config.badAngleThresholdRad;
    // Scale close-shot clear threshold proportionally on smaller KidSize fields
    const double fieldScale = std::clamp(ctx.field.length / 14.0, 0.65, 1.25);
    const double baseClearRange = ctx.config.directShotClearRange * fieldScale;
    const double effectiveClearRange =
        (ctx.prevAction == Action::Pass && inCommitWindow)
        ? baseClearRange * 0.80
        : (ctx.prevAction == Action::Shoot ? std::max(baseClearRange, ctx.config.directShotExitRange * fieldScale) : baseClearRange);

    if (ballDistToGoal <= effectiveClearRange &&
        !shotBlocked && !badAngle && !underPressure) {
        out.action = Action::Shoot;
        out.reason = "close_clear_shot";
        return out;
    }

    const double minDist = std::max(0.5, ctx.config.minPassDistance);
    const double maxDist = std::max(minDist + 0.2, ctx.config.maxPassDistance);
    const double xLimit = ctx.field.length / 2.0 - std::max(0.2, ctx.config.fieldMargin);
    const double yLimit = ctx.field.width / 2.0 - std::max(0.2, ctx.config.fieldMargin);

    auto computeTargetForTeammate = [&](const TeammateCandidate &tm) -> Point {
        const Point towardGoal = normalizedOr(oppGoal - tm.pose);
        const double distApprox = norm(tm.pose - ctx.ball);
        const double adaptiveLead =
            std::max(0.0, ctx.config.leadDistance) * std::clamp(distApprox / 3.0, 0.7, 1.35);
        const Point ledCandidate = clampInsideField(
            tm.pose + towardGoal * adaptiveLead,
            ctx.field,
            ctx.config.fieldMargin);
        const Point rawCandidate = clampInsideField(
            tm.pose, ctx.field, ctx.config.fieldMargin);

        const double ledClearance = std::min(
            passLaneClearance(ctx.ball, ledCandidate, ctx.opponents),
            nearestOpponentDistance(ledCandidate, ctx.opponents));
        const double rawClearance = std::min(
            passLaneClearance(ctx.ball, rawCandidate, ctx.opponents),
            nearestOpponentDistance(rawCandidate, ctx.opponents));
        return ledClearance >= rawClearance ? ledCandidate : rawCandidate;
    };

    // Layer 2: Action commitment (dwell time) while orbiting close to ball in Adjust
    if (inCommitWindow && ctx.prevAction == Action::Pass && ctx.currentReceiverId > 0) {
        for (const auto &tm : ctx.teammates) {
            if (tm.id != ctx.currentReceiverId || !tm.isAlive || !tm.isStriker) continue;
            if (!std::isfinite(tm.ageMs) || tm.ageMs < 0.0 ||
                tm.ageMs > ctx.config.maxTeammateAgeMs || !isFinitePoint(tm.pose)) {
                break;
            }
            const Point target = computeTargetForTeammate(tm);
            const double passDist = norm(target - ctx.ball);
            const double laneClearance = passLaneClearance(ctx.ball, target, ctx.opponents);
            const double receiverClearance = nearestOpponentDistance(target, ctx.opponents);
            // Hold committed pass unless hard-abort condition triggers
            if (passDist >= minDist * 0.85 && passDist <= maxDist * 1.15 &&
                laneClearance >= ctx.config.hardAbortLaneClearance &&
                receiverClearance >= ctx.config.hardAbortLaneClearance) {
                out.shouldPass = true;
                out.action = Action::Pass;
                out.commitmentHeld = true;
                out.receiverId = tm.id;
                out.target = target;
                out.passDir = std::atan2(target.y - ctx.ball.y, target.x - ctx.ball.x);
                out.recommendedPassSpeed = passSpeedForDistance(passDist);
                out.recommendedKickMsec = passDurationMsForDistance(passDist);
                out.score = ctx.config.minScoreThreshold + ctx.config.holdHysteresisBonus;
                out.reason = "committed_pass_hold";
                return out;
            }
            break;
        }
    }

    // If committed to Shoot while close to ball and shot is NOT blocked and NOT under immediate pressure, hold Shoot
    if (inCommitWindow && ctx.prevAction == Action::Shoot && !shotBlocked && !underPressure && !badAngle) {
        out.action = Action::Shoot;
        out.commitmentHeld = true;
        out.reason = "committed_shoot_hold";
        return out;
    }

    double bestScore = -std::numeric_limits<double>::infinity();
    int bestReceiverId = 0;
    Point bestTarget{};
    double bestPassDist = 3.0;
    const char *bestReason = "no_better_teammate";

    const double midfieldRange = std::min(ctx.config.midfieldProgressionRange, 0.55 * ctx.field.length);
    const bool inMidfieldOrOwnHalf = ballDistToGoal >= midfieldRange;
    const double shootOrbitRad = ctx.hasRobotBallAngle
        ? angleDiffAbs(ctx.directShotDir, ctx.robotBallAngleToField)
        : 0.0;

    for (const auto &tm : ctx.teammates) {
        if (!tm.isAlive || !tm.isStriker || tm.id <= 0 || tm.id == ctx.kickerId) {
            continue;
        }
        if (!std::isfinite(tm.ageMs) || tm.ageMs < 0.0 ||
            tm.ageMs > ctx.config.maxTeammateAgeMs) {
            continue;
        }
        if (!isFinitePoint(tm.pose)) continue;
        if (std::fabs(tm.pose.x) > xLimit + 0.4 || std::fabs(tm.pose.y) > yLimit + 0.4) {
            continue;
        }

        const Point target = computeTargetForTeammate(tm);
        const double passDist = norm(target - ctx.ball);
        if (passDist < minDist || passDist > maxDist) continue;

        const bool isCurrentReceiver = (tm.id == ctx.currentReceiverId);
        const double reqLaneClearance = isCurrentReceiver
            ? std::min(ctx.config.minPassLaneClearance, ctx.config.passLaneExitClearance)
            : ctx.config.minPassLaneClearance;
        const double laneClearance = passLaneClearance(ctx.ball, target, ctx.opponents);
        if (laneClearance < reqLaneClearance) continue;

        const double receiverClearance = nearestOpponentDistance(target, ctx.opponents);
        if (receiverClearance < ctx.config.minReceiverOpponentClearance) continue;

        const double forwardGain = target.x - ctx.ball.x;
        const bool allowCutback = shotBlocked || badAngle || underPressure;
        if (!allowCutback && forwardGain < -0.25) continue;
        if (allowCutback && forwardGain < -std::max(0.0, ctx.config.maxBackwardWhenBlocked)) {
            continue;
        }
        // Defensing outlet must move the ball meaningfully away from our goal
        if (ctx.isDefensing && forwardGain < 0.8) continue;

        const double tmGoalSpan = goalAngleSpanFrom(target, ctx.field);
        const double angleAdvantage = tmGoalSpan - directSpan;
        const bool tmShotBlocked = isShotLaneBlocked(
            target,
            ctx.field,
            ctx.opponents,
            ctx.config.shotBlockCorridorWidth,
            ctx.config.shotBlockMaxDistance);

        const bool forwardSupportTrigger =
            forwardGain >= ctx.config.minForwardGain &&
            angleAdvantage >= ctx.config.minAngleAdvantageRad &&
            !tmShotBlocked;
        const bool badAngleTrigger =
            badAngle && tmGoalSpan > directSpan + 0.08 && !tmShotBlocked;
        const bool blockedTrigger = shotBlocked && !tmShotBlocked;
        const bool pressureTrigger =
            underPressure && forwardGain >= (ctx.isDefensing ? 0.8 : -0.5);
        const bool midfieldProgressionTrigger =
            inMidfieldOrOwnHalf && forwardGain >= 1.0 &&
            laneClearance >= ctx.config.minPassLaneClearance + 0.10;

        if (!blockedTrigger && !badAngleTrigger && !forwardSupportTrigger &&
            !pressureTrigger && !midfieldProgressionTrigger) {
            continue;
        }

        const double passDirCand = std::atan2(target.y - ctx.ball.y, target.x - ctx.ball.x);
        const double passStanceClear = stancePointClearance(
            ctx.ball, passDirCand, ctx.opponents, ctx.config.stanceBackoff);
        if (ctx.config.minStanceClearance > 0.0 &&
            passStanceClear < ctx.config.minStanceClearance * 0.80) {
            continue;
        }

        const double clampedForward = std::clamp(forwardGain, -1.0, 3.5);
        double score =
            1.1 * std::min(laneClearance, 2.5) +
            0.7 * std::min(receiverClearance, 2.5) +
            0.45 * clampedForward +
            2.2 * angleAdvantage -
            0.15 * std::fabs(passDist - 3.0);
        if (ctx.config.minStanceClearance > 0.0 &&
            passStanceClear < ctx.config.minStanceClearance + 0.25) {
            score -= 0.45 * ((ctx.config.minStanceClearance + 0.25) - passStanceClear);
        }
        if (blockedTrigger) score += 1.4;
        if (pressureTrigger) score += 1.1;
        if (isCurrentReceiver) {
            score += std::max(0.0, ctx.config.holdHysteresisBonus);
        }

        // Layer 3: Alignment / orbit cost when close to ball (avoid aborting an already-aligned shot)
        if (ctx.hasRobotBallAngle && ctx.ballRange <= 1.2 && !shotBlocked && !underPressure) {
            const double passOrbitRad = angleDiffAbs(passDirCand, ctx.robotBallAngleToField);
            if (passOrbitRad > shootOrbitRad + 0.35) {
                score -= ctx.config.alignmentCostWeight * (passOrbitRad - shootOrbitRad);
            }
        }

        // Layer 4: Anti ping-pong — do not bounce the ball straight back to lastPasserId
        // during the cooldown unless it is a genuine forward wall-pass into open shooting space.
        const bool isBounceBack =
            ctx.lastPasserId > 0 &&
            tm.id == ctx.lastPasserId &&
            ctx.msSinceLastPassReceived >= 0.0 &&
            ctx.msSinceLastPassReceived < ctx.config.bounceBackCooldownMs;
        if (isBounceBack) {
            const bool genuineWallPass =
                forwardGain >= ctx.config.wallPassMinForwardGain && !tmShotBlocked;
            if (!genuineWallPass) {
                continue;
            }
        }

        if (score > bestScore + 1e-9 ||
            (std::fabs(score - bestScore) <= 1e-9 &&
             (bestReceiverId == 0 || tm.id < bestReceiverId))) {
            bestScore = score;
            bestReceiverId = tm.id;
            bestTarget = target;
            bestPassDist = passDist;
            if (blockedTrigger) {
                bestReason = "shot_blocked_pass";
            } else if (pressureTrigger) {
                bestReason = ctx.isDefensing ? "defensive_outlet_pass" : "under_pressure_pass";
            } else if (forwardSupportTrigger) {
                bestReason = "forward_support_pass";
            } else if (midfieldProgressionTrigger) {
                bestReason = "midfield_progression_pass";
            } else {
                bestReason = "narrow_angle_pass";
            }
        }
    }

    double effectiveThreshold = ctx.config.minScoreThreshold;
    if (ctx.passChainCount >= ctx.config.maxPassChainWithoutProgress &&
        !shotBlocked && !underPressure) {
        effectiveThreshold += 0.55;
    }

    if (bestReceiverId > 0 && bestScore >= effectiveThreshold) {
        out.shouldPass = true;
        out.action = Action::Pass;
        out.receiverId = bestReceiverId;
        out.target = bestTarget;
        out.passDir = std::atan2(bestTarget.y - ctx.ball.y, bestTarget.x - ctx.ball.x);
        out.recommendedPassSpeed = passSpeedForDistance(bestPassDist);
        out.recommendedKickMsec = passDurationMsForDistance(bestPassDist);
        out.score = bestScore;
        out.reason = bestReason;
        return out;
    }

    // Third option: lateral evasive dribble when shot is blocked and no open receiver exists
    if (shotBlocked && ctx.config.enableDribbleFallback) {
        const auto [side, dir] = chooseEvadeDribbleDirection(
            ctx.ball,
            ctx.directShotDir,
            ctx.field,
            ctx.opponents,
            ctx.preferredAvoidanceSide,
            ctx.prevDribbleSide,
            ctx.config.fieldMargin);
        out.action = Action::Dribble;
        out.dribbleSide = side;
        out.dribbleDir = dir;
        out.recommendedPassSpeed = 0.72;
        out.recommendedKickMsec = 700;
        out.reason = "shot_blocked_dribble_evade";
        return out;
    }

    out.action = Action::Shoot;
    out.reason = shotBlocked ? "shot_blocked_no_open_receiver" : "shoot_preferred";
    return out;
}

} // namespace open_play_pass_policy
