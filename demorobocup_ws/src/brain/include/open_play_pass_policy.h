#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace open_play_pass_policy {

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
    double shotBlockMaxDistance = 4.5;
    double minPassLaneClearance = 0.65;
    double minReceiverOpponentClearance = 0.75;
    double directShotClearRange = 3.2;
    double badAngleThresholdRad = 0.35;
    double minAngleAdvantageRad = 0.12;
    double minScoreThreshold = 1.15;
    double leadDistance = 0.35;
    double holdHysteresisBonus = 0.35;
    double fieldMargin = 0.60;
    double maxTeammateAgeMs = 2000.0;
    double maxBackwardWhenBlocked = 1.5;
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
};

struct Decision {
    bool shouldPass = false;
    int receiverId = 0;
    Point target{};
    double passDir = 0.0;
    double score = 0.0;
    bool shotBlocked = false;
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
    double best = 4.0;
    for (const auto &opp : opponents) {
        if (!isFinitePoint(opp)) continue;
        best = std::min(best, pointSegmentDistance(opp, start, end));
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
    const bool shotBlocked = isShotLaneBlocked(
        ctx.ball,
        ctx.field,
        ctx.opponents,
        ctx.config.shotBlockCorridorWidth,
        ctx.config.shotBlockMaxDistance);
    out.shotBlocked = shotBlocked;

    const bool badAngle = directSpan < ctx.config.badAngleThresholdRad;
    if (ballDistToGoal <= ctx.config.directShotClearRange &&
        !shotBlocked && !badAngle) {
        out.reason = "close_clear_shot";
        return out;
    }

    double bestScore = -std::numeric_limits<double>::infinity();
    int bestReceiverId = 0;
    Point bestTarget{};
    const char *bestReason = "no_better_teammate";

    const double minDist = std::max(0.5, ctx.config.minPassDistance);
    const double maxDist = std::max(minDist + 0.2, ctx.config.maxPassDistance);
    const double xLimit = ctx.field.length / 2.0 - std::max(0.2, ctx.config.fieldMargin);
    const double yLimit = ctx.field.width / 2.0 - std::max(0.2, ctx.config.fieldMargin);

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

        const Point towardGoal = normalizedOr(oppGoal - tm.pose);
        const Point ledCandidate = clampInsideField(
            tm.pose + towardGoal * std::max(0.0, ctx.config.leadDistance),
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
        const Point target = ledClearance >= rawClearance ? ledCandidate : rawCandidate;

        const double passDist = norm(target - ctx.ball);
        if (passDist < minDist || passDist > maxDist) continue;

        const double laneClearance = passLaneClearance(ctx.ball, target, ctx.opponents);
        if (laneClearance < ctx.config.minPassLaneClearance) continue;

        const double receiverClearance = nearestOpponentDistance(target, ctx.opponents);
        if (receiverClearance < ctx.config.minReceiverOpponentClearance) continue;

        const double forwardGain = target.x - ctx.ball.x;
        const bool allowCutback = shotBlocked || badAngle;
        if (!allowCutback && forwardGain < -0.25) continue;
        if (allowCutback && forwardGain < -std::max(0.0, ctx.config.maxBackwardWhenBlocked)) {
            continue;
        }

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

        if (!blockedTrigger && !badAngleTrigger && !forwardSupportTrigger) {
            continue;
        }

        const double clampedForward = std::clamp(forwardGain, -1.0, 3.5);
        double score =
            1.1 * std::min(laneClearance, 2.5) +
            0.7 * std::min(receiverClearance, 2.5) +
            0.45 * clampedForward +
            2.2 * angleAdvantage -
            0.15 * std::fabs(passDist - 3.0);
        if (blockedTrigger) score += 1.4;
        if (tm.id == ctx.currentReceiverId) {
            score += std::max(0.0, ctx.config.holdHysteresisBonus);
        }

        if (score > bestScore + 1e-9 ||
            (std::fabs(score - bestScore) <= 1e-9 &&
             (bestReceiverId == 0 || tm.id < bestReceiverId))) {
            bestScore = score;
            bestReceiverId = tm.id;
            bestTarget = target;
            if (blockedTrigger) {
                bestReason = "shot_blocked_pass";
            } else if (forwardSupportTrigger) {
                bestReason = "forward_support_pass";
            } else {
                bestReason = "narrow_angle_pass";
            }
        }
    }

    if (bestReceiverId > 0 && bestScore >= ctx.config.minScoreThreshold) {
        out.shouldPass = true;
        out.receiverId = bestReceiverId;
        out.target = bestTarget;
        out.passDir = std::atan2(bestTarget.y - ctx.ball.y, bestTarget.x - ctx.ball.x);
        out.score = bestScore;
        out.reason = bestReason;
        return out;
    }

    out.reason = shotBlocked ? "shot_blocked_no_open_receiver" : "shoot_preferred";
    return out;
}

} // namespace open_play_pass_policy
