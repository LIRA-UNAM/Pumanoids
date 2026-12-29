#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string_view>
#include <vector>

namespace freekick_policy {

enum class Type : uint8_t {
    None = 0,
    Direct = 1,
    Indirect = 2,
};

// Values are ordered so a newer phase can be adopted monotonically over UDP.
enum class Phase : uint8_t {
    Inactive = 0,
    Preparing = 1,
    Released = 2,
    FirstTouchKicking = 3,
    AwaitingSecondTouch = 4,
    SecondTouchKicking = 5,
    Complete = 6,
};

struct Point {
    double x = 0.0;
    double y = 0.0;
};

struct Field {
    double length = 9.0;
    double width = 6.0;
};

struct PlanAuthority {
    uint32_t leaderTerm = 0;
    int kickerId = 0;
    uint32_t eventId = 0;
    uint64_t proposerBootId = 0;
};

inline Point operator+(const Point &lhs, const Point &rhs)
{
    return {lhs.x + rhs.x, lhs.y + rhs.y};
}

inline Point operator-(const Point &lhs, const Point &rhs)
{
    return {lhs.x - rhs.x, lhs.y - rhs.y};
}

inline Point operator*(const Point &point, double scale)
{
    return {point.x * scale, point.y * scale};
}

inline double norm(const Point &point)
{
    return std::hypot(point.x, point.y);
}

inline Point normalizedOr(const Point &point, const Point &fallback = {1.0, 0.0})
{
    const double length = norm(point);
    if (!std::isfinite(length) || length < 1e-6) return fallback;
    return point * (1.0 / length);
}

inline Point projectInsideField(Point point, const Field &field,
                                double boundaryMargin = 0.35)
{
    const double xLimit = std::max(0.0, field.length / 2.0 - boundaryMargin);
    const double yLimit = std::max(0.0, field.width / 2.0 - boundaryMargin);
    point.x = std::clamp(point.x, -xLimit, xLimit);
    point.y = std::clamp(point.y, -yLimit, yLimit);
    return point;
}

inline double pointSegmentDistance(const Point &point,
                                   const Point &start,
                                   const Point &end)
{
    const Point segment = end - start;
    const double lengthSquared =
        segment.x * segment.x + segment.y * segment.y;
    if (lengthSquared < 1e-9) return norm(point - start);
    const Point relative = point - start;
    const double t = std::clamp(
        (relative.x * segment.x + relative.y * segment.y) / lengthSquared,
        0.0,
        1.0);
    return norm(point - (start + segment * t));
}

inline Point constrainPassDistance(Point candidate, const Point &ball,
                                   const Field &field)
{
    const double minDistance = std::clamp(0.15 * field.length, 1.25, 2.4);
    const double maxDistance = std::clamp(0.36 * field.length, 3.0, 5.5);
    Point direction = candidate - ball;
    const double distance = norm(direction);
    direction = normalizedOr(direction);
    if (distance < minDistance) return ball + direction * minDistance;
    if (distance > maxDistance) return ball + direction * maxDistance;
    return candidate;
}

inline double nearestOpponentDistance(const Point &point,
                                      const std::vector<Point> &opponents)
{
    double result = 4.0;
    for (const Point &opponent : opponents) {
        if (!std::isfinite(opponent.x) || !std::isfinite(opponent.y)) continue;
        result = std::min(result, norm(point - opponent));
    }
    return result;
}

inline double passLaneClearance(const Point &ball, const Point &target,
                                const std::vector<Point> &opponents)
{
    double result = 4.0;
    for (const Point &opponent : opponents) {
        if (!std::isfinite(opponent.x) || !std::isfinite(opponent.y)) continue;
        result = std::min(
            result, pointSegmentDistance(opponent, ball, target));
    }
    return result;
}

inline double indirectPassScore(const Point &ball, const Point &target,
                                const Point &receiver,
                                const std::vector<Point> &opponents)
{
    const double targetClearance = nearestOpponentDistance(target, opponents);
    const double laneClearance = passLaneClearance(ball, target, opponents);
    const double receiverTravel = norm(target - receiver);
    const double forwardProgress = target.x - ball.x;
    return 1.8 * std::min(laneClearance, 2.5) +
           1.3 * std::min(targetClearance, 2.5) -
           0.75 * receiverTravel + 0.08 * forwardProgress;
}

inline Point chooseIndirectPassTarget(const Point &ball,
                                      const Point &receiver,
                                      const std::vector<Point> &opponents,
                                      const Field &field,
                                      bool avoidDirectGoal = false,
                                      double goalWidth = 2.6)
{
    const Point towardGoal = normalizedOr(
        {field.length / 2.0 - receiver.x, -receiver.y});
    const Point ballToReceiver = normalizedOr(receiver - ball, towardGoal);
    const Point lateral{-ballToReceiver.y, ballToReceiver.x};

    std::array<Point, 15> candidates{};
    std::size_t candidateCount = 0;
    for (double lead : {0.0, 0.45, 0.9}) {
        for (double side : {0.0, -0.7, 0.7}) {
            candidates[candidateCount++] =
                receiver + towardGoal * lead + lateral * side;
        }
    }
    for (double side : {-1.2, 1.2}) {
        candidates[candidateCount++] = receiver + lateral * side;
        candidates[candidateCount++] =
            ball + ballToReceiver * std::clamp(
                0.24 * field.length, 1.8, 4.0) + lateral * side;
    }
    candidates[candidateCount++] =
        ball + ballToReceiver * std::clamp(0.24 * field.length, 1.8, 4.0);
    candidates[candidateCount++] =
        receiver + towardGoal * 0.6 - lateral * 1.5;

    auto crossesGoal = [&](const Point &cand) -> bool {
        if (!avoidDirectGoal) return false;
        const Point dir = cand - ball;
        if (!std::isfinite(dir.x) || !std::isfinite(dir.y) || dir.x <= 1e-4) return false;
        const double goalLineX = field.length / 2.0;
        if (ball.x >= goalLineX - 1e-4) return false;
        const double t = (goalLineX - ball.x) / dir.x;
        if (t <= 0.0) return false;
        const double yAtGoal = ball.y + t * dir.y;
        return std::fabs(yAtGoal) <= (std::max(0.5, goalWidth / 2.0) + 0.35);
    };

    Point best = projectInsideField(
        constrainPassDistance(receiver, ball, field), field);
    double bestScore = -std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < candidateCount; ++i) {
        Point candidate = constrainPassDistance(candidates[i], ball, field);
        candidate = projectInsideField(candidate, field);
        // Clamping at a touchline can shorten the pass, so enforce once more.
        candidate = projectInsideField(
            constrainPassDistance(candidate, ball, field), field);

        double score = indirectPassScore(
            ball, candidate, receiver, opponents);
        if (crossesGoal(candidate)) {
            score -= 10.0; // strong safety veto against indirect kick entering opponent goal directly
        }
        if (score > bestScore + 1e-9) {
            best = candidate;
            bestScore = score;
        }
    }
    return best;
}

inline bool isExecutionActive(Phase phase)
{
    return phase >= Phase::Released && phase < Phase::Complete;
}

inline bool visualKickContextAllowed(bool executionActive,
                                     bool plannedActor,
                                     bool normalPlayEligible)
{
    return executionActive ? plannedActor : normalPlayEligible;
}

inline bool executionExpired(Phase phase, double elapsedMs,
                             double timeoutMs)
{
    return isExecutionActive(phase) &&
        std::isfinite(elapsedMs) && elapsedMs >= 0.0 &&
        std::isfinite(timeoutMs) && timeoutMs >= 0.0 &&
        elapsedMs > timeoutMs;
}

inline bool hasValidReceiver(Type type, int kickerId, int receiverId,
                             int playerCount)
{
    if (type != Type::Indirect) return receiverId == 0;
    return receiverId >= 1 && receiverId <= playerCount &&
           receiverId != kickerId;
}

inline bool authorityBetter(const PlanAuthority &candidate,
                            const PlanAuthority &current)
{
    if (candidate.leaderTerm != current.leaderTerm) {
        return candidate.leaderTerm > current.leaderTerm;
    }
    if (candidate.kickerId != current.kickerId) {
        if (candidate.kickerId <= 0) return false;
        if (current.kickerId <= 0) return true;
        return candidate.kickerId < current.kickerId;
    }
    // Event IDs are local to a process boot. Compare the boot identity first
    // so a restarted kicker cannot lose to an old plan merely because its
    // event counter restarted at a smaller value.
    if (candidate.proposerBootId != current.proposerBootId) {
        return candidate.proposerBootId > current.proposerBootId;
    }
    if (candidate.eventId != current.eventId) {
        return candidate.eventId > current.eventId;
    }
    return false;
}

inline uint8_t packetForwardDistance(uint8_t from, uint8_t to)
{
    return static_cast<uint8_t>(to - from);
}

// GameController packet numbers are uint8 values and wrap at 255. A packet is
// newer when it is ahead in the forward half of the sequence space; the
// half-range rule makes duplicate and reordered UDP packets unambiguous.
inline bool packetNewer(uint8_t candidate, uint8_t current)
{
    const uint8_t distance = packetForwardDistance(current, candidate);
    return distance != 0 && distance < 128;
}

inline bool packetInRestartWindow(uint8_t planPacket, uint8_t stopPacket,
                                  uint8_t currentPacket,
                                  uint8_t earlyTolerance = 3,
                                  uint8_t futureTolerance = 3)
{
    const uint8_t stopToCurrent = packetForwardDistance(
        stopPacket, currentPacket);
    if (stopToCurrent >= 128) return false;

    const uint8_t stopToPlan = packetForwardDistance(stopPacket, planPacket);
    if (stopToPlan <= stopToCurrent) return true;
    if (packetForwardDistance(planPacket, stopPacket) <= earlyTolerance) {
        return true;
    }
    return packetForwardDistance(currentPacket, planPacket) <= futureTolerance;
}

inline bool packetRecent(uint8_t planPacket, uint8_t currentPacket,
                         uint8_t maximumAge = 64,
                         uint8_t futureTolerance = 3)
{
    return packetForwardDistance(planPacket, currentPacket) <= maximumAge ||
           packetForwardDistance(currentPacket, planPacket) <= futureTolerance;
}

inline int actorForPhase(Type type, Phase phase, int kickerId, int receiverId)
{
    if (type == Type::Indirect && receiverId <= 0) return 0;
    if (phase == Phase::Released || phase == Phase::FirstTouchKicking) {
        return kickerId;
    }
    if (type == Type::Indirect &&
        (phase == Phase::AwaitingSecondTouch ||
         phase == Phase::SecondTouchKicking)) {
        return receiverId;
    }
    return 0;
}

inline Phase kickStarted(Type type, Phase phase)
{
    if (phase == Phase::Released) return Phase::FirstTouchKicking;
    if (type == Type::Indirect && phase == Phase::AwaitingSecondTouch) {
        return Phase::SecondTouchKicking;
    }
    return phase;
}

inline Phase kickCompleted(Type type, Phase phase)
{
    if (phase == Phase::FirstTouchKicking) {
        return type == Type::Indirect
            ? Phase::AwaitingSecondTouch
            : Phase::Complete;
    }
    if (type == Type::Indirect && phase == Phase::SecondTouchKicking) {
        return Phase::Complete;
    }
    return phase;
}

struct SetPlayTeammate {
    int id = 0;
    Point pose{};
    bool isAlive = false;
    bool isStriker = false;
};

struct SetPlayTargetResult {
    bool found = false;
    bool isPassToTeammate = false;
    int receiverId = 0;
    Point target{};
    const char *reason = "none";
};

// RoboCup Humanoid / HSL 2026 Laws of the Game classification:
// - THROW_IN and INDIRECT_FREEKICK cannot score directly -> Type::Indirect (2 touches).
// - DIRECT_FREEKICK, PENALTY_KICK, GOAL_KICK, CORNER_KICK allow a direct goal against opponent.
inline Type classifySetPlay(std::string_view realSubState)
{
    if (realSubState == "DIRECT_FREEKICK" ||
        realSubState == "PENALTY_KICK" ||
        realSubState == "GOAL_KICK" ||
        realSubState == "CORNER_KICK") {
        return Type::Direct;
    }
    if (realSubState == "INDIRECT_FREEKICK" ||
        realSubState == "THROW_IN") {
        return Type::Indirect;
    }
    return Type::None;
}

inline bool allowsDirectGoal(std::string_view realSubState)
{
    if (realSubState == "THROW_IN" ||
        realSubState == "INDIRECT_FREEKICK" ||
        realSubState == "KICKOFF") {
        return false;
    }
    return realSubState == "DIRECT_FREEKICK" ||
           realSubState == "PENALTY_KICK" ||
           realSubState == "GOAL_KICK" ||
           realSubState == "CORNER_KICK" ||
           realSubState == "NONE";
}

// Checks whether the ray from `ball` through `target` crosses the opponent goal opening.
inline bool aimsIntoOpponentGoal(const Point &ball, const Point &target,
                                 const Field &field, double goalWidth = 2.6,
                                 double safetyMargin = 0.35)
{
    const Point dir = target - ball;
    if (!std::isfinite(dir.x) || !std::isfinite(dir.y) || dir.x <= 1e-4) {
        return false;
    }
    const double goalLineX = field.length / 2.0;
    if (ball.x >= goalLineX - 1e-4) return false;
    const double t = (goalLineX - ball.x) / dir.x;
    if (t <= 0.0) return false;
    const double yAtGoal = ball.y + t * dir.y;
    const double halfOpening = std::max(0.5, goalWidth / 2.0) + std::max(0.0, safetyMargin);
    return std::fabs(yAtGoal) <= halfOpening;
}

// Fallback target for THROW_IN when no teammate is available: strictly inside the field
// and guaranteed NOT to aim into the opponent's goal (which would concede a goal kick).
inline Point chooseSafeThrowInFallbackTarget(
    const Point &ball,
    const std::vector<Point> &opponents,
    const Field &field,
    double goalWidth = 2.6)
{
    const double inwardSign = ball.y >= 0.0 ? -1.0 : 1.0;
    const double inwardStep = std::clamp(0.28 * field.width, 1.4, 2.8);
    const bool nearOpponentGoalLine = ball.x > (field.length / 2.0 - 2.0);
    const std::array<Point, 6> candidates = {
        Point{nearOpponentGoalLine ? ball.x - 0.35 : ball.x + 1.2, ball.y + inwardSign * inwardStep},
        Point{nearOpponentGoalLine ? ball.x - 0.70 : ball.x + 0.5, ball.y + inwardSign * (inwardStep * 1.25)},
        Point{ball.x - 0.25, ball.y + inwardSign * inwardStep},
        Point{ball.x - 0.8, ball.y + inwardSign * inwardStep},
        Point{ball.x - 1.5, ball.y + inwardSign * (inwardStep * 0.9)},
        Point{std::min(ball.x - 0.5, field.length / 2.0 - 2.2), 0.0},
    };

    Point best = projectInsideField(
        Point{ball.x - 0.35, ball.y + inwardSign * inwardStep}, field, 0.55);
    double bestScore = -std::numeric_limits<double>::infinity();
    for (Point c : candidates) {
        c = projectInsideField(c, field, 0.55);
        if (norm(c - ball) < 0.8) continue;
        if (nearOpponentGoalLine && c.x > ball.x + 1e-3) continue;
        if (aimsIntoOpponentGoal(ball, c, field, goalWidth, 0.45)) continue;
        const double laneClear = passLaneClearance(ball, c, opponents);
        const double endClear = nearestOpponentDistance(c, opponents);
        const double forwardBonus = 0.20 * std::clamp(c.x - ball.x, -1.5, 2.0);
        const double score = 1.5 * std::min(laneClear, 2.5) +
                             1.0 * std::min(endClear, 2.5) + forwardBonus;
        if (score > bestScore + 1e-9) {
            bestScore = score;
            best = c;
        }
    }
    return best;
}

// Teammate- and opponent-aware target for CORNER_KICK (replaces blind kick to (0, 0)).
inline SetPlayTargetResult chooseCornerKickTarget(
    const Point &ball,
    int kickerId,
    const std::vector<SetPlayTeammate> &teammates,
    const std::vector<Point> &opponents,
    const Field &field)
{
    SetPlayTargetResult best{};
    double bestScore = -std::numeric_limits<double>::infinity();

    for (const auto &tm : teammates) {
        if (!tm.isAlive || !tm.isStriker || tm.id <= 0 || tm.id == kickerId) continue;
        if (!std::isfinite(tm.pose.x) || !std::isfinite(tm.pose.y)) continue;
        const Point target = chooseIndirectPassTarget(ball, tm.pose, opponents, field);
        const double dist = norm(target - ball);
        if (dist < 1.2 || dist > std::max(5.5, 0.55 * field.length)) continue;
        const double laneClear = passLaneClearance(ball, target, opponents);
        const double endClear = nearestOpponentDistance(target, opponents);
        if (laneClear < 0.55 || endClear < 0.65) continue;
        const double distToGoal = norm(Point{field.length / 2.0, 0.0} - target);
        const double score = 1.5 * std::min(laneClear, 2.5) +
                             1.2 * std::min(endClear, 2.5) -
                             0.25 * distToGoal;
        if (score > bestScore + 1e-9) {
            bestScore = score;
            best.found = true;
            best.isPassToTeammate = true;
            best.receiverId = tm.id;
            best.target = target;
            best.reason = "corner_teammate_pass";
        }
    }
    if (best.found) return best;

    // Opponent-aware attacking-box fallback points (near penalty spot, far post, top of box).
    const double cornerSign = ball.y >= 0.0 ? 1.0 : -1.0;
    const double goalX = field.length / 2.0;
    const double penaltyX = goalX - std::clamp(0.16 * field.length, 1.4, 2.5);
    const double topBoxX = goalX - std::clamp(0.26 * field.length, 2.2, 3.8);
    const std::array<Point, 4> fallbacks = {
        Point{penaltyX, 0.0},
        Point{penaltyX, -cornerSign * std::clamp(0.16 * field.width, 0.9, 1.8)},
        Point{topBoxX, -cornerSign * std::clamp(0.10 * field.width, 0.5, 1.2)},
        Point{topBoxX, cornerSign * std::clamp(0.10 * field.width, 0.5, 1.2)},
    };
    best.target = projectInsideField(fallbacks[0], field, 0.5);
    best.found = true;
    best.isPassToTeammate = false;
    best.reason = "corner_open_box_fallback";
    for (Point c : fallbacks) {
        c = projectInsideField(c, field, 0.5);
        const double laneClear = passLaneClearance(ball, c, opponents);
        const double endClear = nearestOpponentDistance(c, opponents);
        const double score = 1.6 * std::min(laneClear, 2.5) +
                             1.4 * std::min(endClear, 2.5);
        if (score > bestScore + 1e-9) {
            bestScore = score;
            best.target = c;
        }
    }
    return best;
}

// Outlet pass selector for GOAL_KICK and non-emergency goalkeeper clearances.
// Returns found=false when no teammate has a safe forward outlet (caller keeps radial clearance).
inline SetPlayTargetResult chooseGoalKickPassTarget(
    const Point &ball,
    int kickerId,
    const std::vector<SetPlayTeammate> &teammates,
    const std::vector<Point> &opponents,
    const Field &field,
    double minLaneClearance = 0.75,
    double minReceiverClearance = 0.75)
{
    SetPlayTargetResult best{};
    double bestScore = -std::numeric_limits<double>::infinity();
    const double maxDist = std::clamp(0.65 * field.length, 4.5, 7.5);

    for (const auto &tm : teammates) {
        if (!tm.isAlive || !tm.isStriker || tm.id <= 0 || tm.id == kickerId) continue;
        if (!std::isfinite(tm.pose.x) || !std::isfinite(tm.pose.y)) continue;
        // Must clear forward out of our defensive danger zone
        if (tm.pose.x < ball.x + 0.8) continue;
        const Point target = projectInsideField(tm.pose, field, 0.6);
        const double dist = norm(target - ball);
        if (dist < 1.6 || dist > maxDist) continue;
        const double laneClear = passLaneClearance(ball, target, opponents);
        const double endClear = nearestOpponentDistance(target, opponents);
        if (laneClear < minLaneClearance || endClear < minReceiverClearance) continue;

        // Slight preference for wide outlets (away from crowded center corridor)
        const double wideBonus = 0.25 * std::min(std::fabs(target.y), 2.5);
        const double forwardGain = std::clamp(target.x - ball.x, 0.8, 5.0);
        const double score = 1.4 * std::min(laneClear, 2.5) +
                             1.1 * std::min(endClear, 2.5) +
                             0.35 * forwardGain + wideBonus;
        if (score > bestScore + 1e-9) {
            bestScore = score;
            best.found = true;
            best.isPassToTeammate = true;
            best.receiverId = tm.id;
            best.target = target;
            best.reason = "goal_kick_outlet_pass";
        }
    }
    return best;
}

// Legal KICKOFF restart target (HSL Law 8: cannot score directly from kick-off;
// ball must touch another player or leave the center circle before a shot on goal).
inline SetPlayTargetResult chooseKickoffRestartTarget(
    const Point &ball,
    int kickerId,
    const std::vector<SetPlayTeammate> &teammates,
    const std::vector<Point> &opponents,
    const Field &field,
    double circleRadius)
{
    SetPlayTargetResult best{};
    double bestScore = -std::numeric_limits<double>::infinity();
    const double safeRadius = std::max(0.5, circleRadius);

    for (const auto &tm : teammates) {
        if (!tm.isAlive || !tm.isStriker || tm.id <= 0 || tm.id == kickerId) continue;
        if (!std::isfinite(tm.pose.x) || !std::isfinite(tm.pose.y)) continue;
        const Point target = projectInsideField(tm.pose, field, 0.6);
        const double dist = norm(target - ball);
        if (dist < 1.0 || dist > std::max(4.5, 0.45 * field.length)) continue;
        // Prefer teammates near midfield or slightly behind/beside for safe short touch
        if (target.x < -field.length / 4.0) continue;
        const double laneClear = passLaneClearance(ball, target, opponents);
        const double endClear = nearestOpponentDistance(target, opponents);
        if (laneClear < 0.60 || endClear < 0.65) continue;
        const double score = 1.5 * std::min(laneClear, 2.5) +
                             1.0 * std::min(endClear, 2.5) -
                             0.20 * std::fabs(dist - 2.0);
        if (score > bestScore + 1e-9) {
            bestScore = score;
            best.found = true;
            best.isPassToTeammate = true;
            best.receiverId = tm.id;
            best.target = target;
            best.reason = "kickoff_short_pass";
        }
    }
    if (best.found) return best;

    // Solo fallback: push the ball cleanly outside the center circle away from nearest opponent,
    // without aiming straight into the opponent goal.
    const Point leftExit{safeRadius + 0.45, std::min(safeRadius + 0.35, field.width * 0.25)};
    const Point rightExit{safeRadius + 0.45, -std::min(safeRadius + 0.35, field.width * 0.25)};
    const double leftClear = std::min(
        passLaneClearance(ball, leftExit, opponents),
        nearestOpponentDistance(leftExit, opponents));
    const double rightClear = std::min(
        passLaneClearance(ball, rightExit, opponents),
        nearestOpponentDistance(rightExit, opponents));
    best.found = true;
    best.isPassToTeammate = false;
    best.target = projectInsideField(leftClear >= rightClear ? leftExit : rightExit, field, 0.6);
    best.reason = "kickoff_solo_exit_circle";
    return best;
}

} // namespace freekick_policy
