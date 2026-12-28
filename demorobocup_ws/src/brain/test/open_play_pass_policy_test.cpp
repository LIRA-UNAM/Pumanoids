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
    std::cout << "open_play_pass_policy_test passed!" << std::endl;
    return 0;
}
