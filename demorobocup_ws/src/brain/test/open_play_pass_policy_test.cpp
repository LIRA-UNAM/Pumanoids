#include <cassert>
#include <cmath>
#include <cstring>
#include <iostream>

#include "open_play_pass_policy.h"

namespace {

using open_play_pass_policy::Config;
using open_play_pass_policy::Context;
using open_play_pass_policy::Field;
using open_play_pass_policy::Point;

Context makeBaseContext()
{
    Context ctx;
    ctx.field = Field{14.0, 9.0, 2.6, 2.0};
    ctx.config = Config{};
    ctx.kickerId = 2;
    ctx.ball = {1.0, 0.0};
    ctx.kickerPose = {0.7, 0.0};
    ctx.directShotDir = 0.0;
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    return ctx;
}

void testPassesWhenShotBlocked()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {{2.6, 0.05}};
    ctx.teammates = {{3, {2.8, 2.4}, true, true, 120.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shouldPass);
    assert(dec.shotBlocked);
    assert(dec.receiverId == 3);
    assert(std::strcmp(dec.reason, "shot_blocked_pass") == 0);
    assert(dec.passDir > 0.3);
}

void testRejectsBlockedPassLane()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {
        {2.6, 0.05},
        {1.9, 1.25},
    };
    ctx.teammates = {{3, {2.8, 2.4}, true, true, 100.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
    assert(dec.shotBlocked);
}

void testShootsDirectlyWhenCloseClear()
{
    Context ctx = makeBaseContext();
    ctx.ball = {4.8, 0.1};
    ctx.kickerPose = {4.5, 0.1};
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    ctx.teammates = {{3, {4.5, -2.0}, true, true, 80.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
    assert(std::strcmp(dec.reason, "close_clear_shot") == 0);
}

void testPassesFromNarrowWingAngle()
{
    Context ctx = makeBaseContext();
    ctx.ball = {5.5, 3.6};
    ctx.kickerPose = {5.3, 3.8};
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    ctx.teammates = {{3, {4.4, 0.6}, true, true, 100.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shouldPass);
    assert(dec.receiverId == 3);
    assert(std::strcmp(dec.reason, "narrow_angle_pass") == 0);
}

void testPassesForwardToBetterSupport()
{
    Context ctx = makeBaseContext();
    ctx.ball = {0.0, 2.5};
    ctx.kickerPose = {-0.3, 2.5};
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    ctx.teammates = {{3, {3.0, 0.4}, true, true, 90.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shouldPass);
    assert(dec.receiverId == 3);
    assert(std::strcmp(dec.reason, "forward_support_pass") == 0);
}

void testIgnoresStaleGoalieAndMarkedTeammates()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {
        {2.6, 0.0},
        {3.2, 2.1},
    };
    ctx.teammates = {
        {1, {-5.5, 0.0}, true, false, 50.0},
        {3, {2.8, -2.2}, true, true, 3500.0},
        {4, {3.0, 2.2}, true, true, 80.0},
    };

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
}

void testAppliesReceiverHysteresis()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {{2.6, 0.0}};
    ctx.currentReceiverId = 4;
    ctx.teammates = {
        {3, {2.8, 2.3}, true, true, 100.0},
        {4, {2.7, -2.3}, true, true, 100.0},
    };

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shouldPass);
    assert(dec.receiverId == 4);
}

void testDisabledNeverPasses()
{
    Context ctx = makeBaseContext();
    ctx.config.enabled = false;
    ctx.opponents = {{2.6, 0.0}};
    ctx.teammates = {{3, {2.8, 2.2}, true, true, 100.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
    assert(std::strcmp(dec.reason, "disabled") == 0);
}

void testHysteresisAndCommitmentPreventOscillation()
{
    // Opponent oscillating around the 0.65m corridor edge across 40 ticks
    Context ctx = makeBaseContext();
    ctx.ballRange = 0.55;
    ctx.teammates = {{3, {2.8, 2.4}, true, true, 80.0}};
    ctx.opponents = {{2.6, 0.60}};
    auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shouldPass && dec.receiverId == 3);

    int flips = 0;
    auto prevAction = dec.action;
    for (int i = 0; i < 40; ++i) {
        // Jitter opponent between 0.62 and 0.72 (inside Schmitt band [0.65, 0.85])
        ctx.opponents = {{2.6, (i % 2 == 0) ? 0.62 : 0.72}};
        ctx.prevShotBlocked = dec.shotBlocked;
        ctx.prevAction = dec.action;
        ctx.currentReceiverId = dec.receiverId;
        ctx.timeSinceCommitMs = static_cast<double>(i * 25); // within 1300 ms
        dec = open_play_pass_policy::evaluate(ctx);
        if (dec.action != prevAction) ++flips;
        prevAction = dec.action;
    }
    assert(flips == 0);
}

void testAlignmentCostProtectsAlignedShot()
{
    Context ctx = makeBaseContext();
    ctx.ball = {2.5, 0.0};
    ctx.kickerPose = {2.1, 0.0};
    ctx.ballRange = 0.40;
    ctx.hasRobotBallAngle = true;
    ctx.robotBallAngleToField = 0.05; // Already lined up for direct shot!
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    // Slightly ahead teammate at 110 deg angle would require huge orbit around the ball
    ctx.teammates = {{3, {2.95, 2.0}, true, true, 90.0}};
    ctx.config.minScoreThreshold = 2.6; // borderline score where orbit penalty decides
    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
    assert(dec.action == open_play_pass_policy::Action::Shoot);
}

void testAntiPingPongRejectsImmediateReturnButAllowsWallPass()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {{2.6, 0.05}};
    ctx.lastPasserId = 3;
    ctx.msSinceLastPassReceived = 1000.0; // within 3500 ms cooldown
    // Returning backward/flat to player 3 is penalized -> rejected
    ctx.teammates = {{3, {0.5, 2.0}, true, true, 100.0}};
    const auto blockedReturn = open_play_pass_policy::evaluate(ctx);
    assert(!blockedReturn.shouldPass);

    // Genuine wall-pass: player 3 sprinted +2.0m ahead with clear shot -> allowed!
    ctx.teammates = {{3, {3.0, 2.0}, true, true, 100.0}};
    const auto wallPass = open_play_pass_policy::evaluate(ctx);
    assert(wallPass.shouldPass && wallPass.receiverId == 3);
}

void testDribbleFallbackWhenShotAndPassBlocked()
{
    Context ctx = makeBaseContext();
    ctx.opponents = {
        {2.4, 0.15}, // blocks direct shot slightly on left
        {1.9, 1.25}, // blocks pass lane to teammate 3
    };
    ctx.teammates = {{3, {2.8, 2.4}, true, true, 100.0}};
    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(!dec.shouldPass);
    assert(dec.action == open_play_pass_policy::Action::Dribble);
    assert(dec.dribbleSide < 0.0); // evades to clear right side
}

void testUnderPressureAndDefensiveOutletAndMidfieldProgression()
{
    // 1) Defensive outlet pass under pressure
    Context defCtx = makeBaseContext();
    defCtx.isDefensing = true;
    defCtx.ball = {-4.0, 0.0};
    defCtx.kickerPose = {-4.3, 0.0};
    defCtx.opponents = {{-3.8, 0.55}}; // within 0.90m pressure radius
    defCtx.teammates = {{3, {-1.5, -2.0}, true, true, 100.0}};
    defCtx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(defCtx.ball, defCtx.field);
    const auto defDec = open_play_pass_policy::evaluate(defCtx);
    assert(defDec.shouldPass && defDec.underPressure && defDec.receiverId == 3);

    // 2) Midfield progression pass even if a distant defender is in receiver's goal cone
    Context midCtx = makeBaseContext();
    midCtx.ball = {-2.0, 0.0};
    midCtx.kickerPose = {-2.3, 0.0};
    midCtx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(midCtx.ball, midCtx.field);
    midCtx.teammates = {{3, {0.5, 2.4}, true, true, 90.0}};
    midCtx.opponents = {{3.8, 1.2}}; // sits in receiver's distant goal cone, NOT blocking pass lane
    const auto midDec = open_play_pass_policy::evaluate(midCtx);
    assert(midDec.shouldPass && midDec.receiverId == 3);
    assert(midDec.recommendedPassSpeed >= 0.65 && midDec.recommendedPassSpeed <= 1.15);
}

void testStancePointOccupancyCheck()
{
    // Close to goal with open front cone, EXCEPT an opponent is standing directly on the
    // direct-shot kicking stance behind the ball -> direct shot is treated as obstructed,
    // so the kicker passes to the open teammate whose kicking stance is clear.
    auto ctx = makeBaseContext();
    ctx.ball = {4.5, 0.0};
    ctx.kickerPose = {3.8, -0.5};
    ctx.directShotDir = 0.0;
    ctx.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx.ball, ctx.field);
    ctx.opponents = {{4.12, 0.0}}; // directly on the shoot stance point (ball - 0.40 * (1, 0))
    ctx.teammates = {{3, {5.2, 2.2}, true, true, 90.0}};

    const auto dec = open_play_pass_policy::evaluate(ctx);
    assert(dec.shotBlocked);
    assert(dec.action == open_play_pass_policy::Action::Pass);
    assert(dec.receiverId == 3);

    // If an opponent occupies the kicking stance for teammate 3 (ball - 0.40 * u_to_3),
    // teammate 3 is rejected and teammate 4 (clear stance) is chosen instead.
    auto ctx2 = makeBaseContext();
    ctx2.ball = {2.0, 0.0};
    ctx2.kickerPose = {1.5, -0.6};
    ctx2.directShotDir = 0.0;
    ctx2.directGoalAngleSpan = open_play_pass_policy::goalAngleSpanFrom(ctx2.ball, ctx2.field);
    ctx2.teammates = {
        {3, {4.0, 2.0}, true, true, 80.0},
        {4, {4.0, -2.0}, true, true, 80.0},
    };
    // Block direct shot AND stand on teammate 3's stance point behind ball (~(1.72, -0.28))
    ctx2.opponents = {{3.5, 0.0}, {1.72, -0.28}};
    const auto dec2 = open_play_pass_policy::evaluate(ctx2);
    assert(dec2.action == open_play_pass_policy::Action::Pass);
    assert(dec2.receiverId == 4);
}

} // namespace

int main()
{
    testPassesWhenShotBlocked();
    testRejectsBlockedPassLane();
    testShootsDirectlyWhenCloseClear();
    testPassesFromNarrowWingAngle();
    testPassesForwardToBetterSupport();
    testIgnoresStaleGoalieAndMarkedTeammates();
    testAppliesReceiverHysteresis();
    testDisabledNeverPasses();
    testHysteresisAndCommitmentPreventOscillation();
    testAlignmentCostProtectsAlignedShot();
    testAntiPingPongRejectsImmediateReturnButAllowsWallPass();
    testDribbleFallbackWhenShotAndPassBlocked();
    testUnderPressureAndDefensiveOutletAndMidfieldProgression();
    testStancePointOccupancyCheck();
    std::cout << "open_play_pass_policy_test passed!" << std::endl;
    return 0;
}
