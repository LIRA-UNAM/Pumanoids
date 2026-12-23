#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "goalkeeper/config.h"
#include "goalkeeper/control.h"
#include "goalkeeper/coordinator.h"
#include "goalkeeper/decision.h"
#include "goalkeeper/perception.h"
#include "goalkeeper/positioning.h"
#include "goalkeeper/prediction.h"

namespace {

constexpr double kEps = 1e-4;

void testBisectorPositioning()
{
    goalkeeper::BlockingPoseInput in{};
    in.field = FD_ADULTSIZE;
    in.robotPose = {-6.5, 0.0, 0.0};
    in.distToGoalline = 0.50;
    in.limitToGoalMouth = true;
    in.lateralMargin = 0.20;

    // 1. Centered ball -> centered on block line
    in.ballReliable = true;
    in.ballField = {0.0, 0.0, 0.0};
    auto rCenter = goalkeeper::computeBlockingPose(in);
    assert(rCenter.usedBisector);
    assert(std::abs(rCenter.targetPose.x - (-FD_ADULTSIZE.length / 2.0 + 0.50)) < kEps);
    assert(std::abs(rCenter.targetPose.y) < kEps);

    // 2. Ball on left wing -> shifts left (+Y) but stays clamped inside goal mouth + margin
    in.ballField = {-3.0, 4.0, 0.0};
    auto rLeft = goalkeeper::computeBlockingPose(in);
    assert(rLeft.usedBisector);
    assert(rLeft.targetPose.y > 0.1);
    assert(rLeft.targetPose.y <= FD_ADULTSIZE.goalWidth / 2.0 + 0.20 + kEps);

    // 3. Ball behind line -> guards near post and faces forward (theta == 0)
    in.ballField = {-7.0, -0.8, 0.0};
    auto rBehind = goalkeeper::computeBlockingPose(in);
    assert(rBehind.targetPose.y < 0.0);
    assert(std::abs(rBehind.targetPose.theta) < kEps);

    // 4. Force centered during Recover/Find -> (blockLineX, 0, 0)
    in.forceCentered = true;
    in.ballField = {-3.0, 3.0, 0.0};
    auto rRecover = goalkeeper::computeBlockingPose(in);
    assert(rRecover.centeredFallback);
    assert(std::abs(rRecover.targetPose.y) < kEps);
    assert(std::abs(rRecover.targetPose.theta) < kEps);
}

void testDecisionPolicy()
{
    using goalkeeper::Decision;
    goalkeeper::DecisionContext ctx{};

    // Unknown ball -> Find
    assert(goalkeeper::decide(ctx).decision == Decision::Find);

    // Incoming shot backed by recent direct obs -> BlockShot
    ctx.incomingShot = true;
    ctx.recentDirectObservation = true;
    assert(goalkeeper::decide(ctx).decision == Decision::BlockShot);

    // Incoming shot with rear ball -> Recover (safety priority!)
    ctx.recentBehindBall = true;
    assert(goalkeeper::decide(ctx).decision == Decision::Recover);

    // Teammate-only ball (not direct) -> Retreat (never chase/kick on team hint!)
    ctx = {};
    ctx.trustworthyBallPosition = true;
    ctx.directBallDetected = false;
    ctx.mayClaimBall = true;
    ctx.teamLead = true;
    assert(goalkeeper::decide(ctx).decision == Decision::Retreat);

    // Close ball direct -> Adjust / Kick even without team lead
    ctx.directBallDetected = true;
    ctx.closeBall = true;
    ctx.teamLead = false;
    ctx.alignedForKick = false;
    assert(goalkeeper::decide(ctx).decision == Decision::Adjust);
    ctx.alignedForKick = true;
    assert(goalkeeper::decide(ctx).decision == Decision::Kick);

    // Autonomous fallback when comms lost -> allows Chase inside claim zone
    ctx = {};
    ctx.trustworthyBallPosition = true;
    ctx.directBallDetected = true;
    ctx.mayClaimBall = true;
    ctx.requireTeamLead = true;
    ctx.teamLead = false;
    ctx.autonomousNoComm = true;
    ctx.ballRange = 1.8;
    ctx.chaseThreshold = 1.1;
    assert(goalkeeper::decide(ctx).decision == Decision::Chase);

    // With comms active and teammate leading -> Retreat
    ctx.autonomousNoComm = false;
    assert(goalkeeper::decide(ctx).decision == Decision::Retreat);

    // Chase hysteresis (10%): wasChasing=true keeps chasing at 1.05m when threshold=1.1m (0.99m)
    ctx.teamLead = true;
    ctx.ballRange = 1.05;
    ctx.wasChasing = false;
    assert(goalkeeper::decide(ctx).decision == Decision::Adjust);
    ctx.wasChasing = true;
    assert(goalkeeper::decide(ctx).decision == Decision::Chase);
}

void testBallPredictionAndForwardIntercept()
{
    goalkeeper::PredictionConfig pcfg{};
    pcfg.blockLineX = -FD_ADULTSIZE.length / 2.0 + 0.50; // -6.58
    pcfg.goalHalfWidth = FD_ADULTSIZE.goalWidth / 2.0;   // 1.30
    pcfg.goalMargin = 0.15;
    pcfg.minSamples = 3;
    pcfg.minSpanSec = 0.06;
    pcfg.deceleration = 0.40;

    // 1. Direct fast shot toward left post (y = +0.8)
    std::vector<goalkeeper::Observation> obs;
    for (int i = 0; i < 6; ++i) {
        double t = i * 0.05;
        obs.push_back({t, -2.0 - 4.0 * t, 0.2 + 0.52 * t});
    }
    auto res = goalkeeper::predictBallTrajectory(obs, pcfg);
    assert(res.valid);
    assert(res.movingTowardOwnGoal);
    assert(res.willReachBlockLine);
    assert(res.threatensGoal);
    assert(res.reason == "threat_detected");
    assert(std::abs(res.interceptX - pcfg.blockLineX) < kEps);
    assert(res.interceptY > 0.5 && res.interceptY < 1.3);

    // 2. Ball stops short before reaching block line
    std::vector<goalkeeper::Observation> slowObs;
    for (int i = 0; i < 6; ++i) {
        double t = i * 0.05;
        slowObs.push_back({t, 0.0 - 0.6 * t, 0.0});
    }
    auto slowRes = goalkeeper::predictBallTrajectory(slowObs, pcfg);
    assert(slowRes.valid);
    assert(!slowRes.willReachBlockLine);
    assert(slowRes.reason == "stops_before_block_line");

    // 3. Ball already past block line
    std::vector<goalkeeper::Observation> pastObs;
    for (int i = 0; i < 5; ++i) {
        double t = i * 0.05;
        pastObs.push_back({t, pcfg.blockLineX - 0.1 - 1.0 * t, 0.0});
    }
    auto pastRes = goalkeeper::predictBallTrajectory(pastObs, pcfg);
    assert(!pastRes.threatensGoal);
    assert(pastRes.reason == "already_past_block_line");

    // 4. Wide shot outside goal
    std::vector<goalkeeper::Observation> wideObs;
    for (int i = 0; i < 6; ++i) {
        double t = i * 0.05;
        wideObs.push_back({t, -3.0 - 3.0 * t, 2.5 + 0.5 * t});
    }
    auto wideRes = goalkeeper::predictBallTrajectory(wideObs, pcfg);
    assert(wideRes.willReachBlockLine);
    assert(!wideRes.threatensGoal);
    assert(wideRes.reason == "outside_goal");

    // 5. Forward interception advances for reachable frontal shot
    goalkeeper::ForwardInterceptInput fi{};
    fi.enabled = true;
    fi.robotPose = {pcfg.blockLineX, 0.0, 0.0};
    fi.ballField = {-2.0, 0.0, 0.0};
    fi.lineIntercept = {pcfg.blockLineX, 0.0};
    fi.lineTimeToInterceptSec = 1.8;
    fi.ballSpeed = 2.6;
    fi.deceleration = 0.40;
    fi.measuredRobotSpeed = 0.6;
    fi.lateralLimit = 1.5;
    auto fres = goalkeeper::computeForwardIntercept(fi);
    assert(fres.frontIntercept);
    assert(fres.forwardActive);
    assert(fres.targetField.x > pcfg.blockLineX + 0.25);
}

void testPerceptionAndHeadScan()
{
    // K1 head limits must clamp scan poses strictly inside [-0.95, 0.95] yaw, [0, 0.82] pitch
    auto wps = goalkeeper::goalkeeperBallScanWaypoints(0.05, 0.38, 0.80, 0.90);
    for (int i = 0; i < 40; ++i) {
        auto p = goalkeeper::closedWaypointPose(wps, i / 40.0);
        assert(p.pitch >= 0.049 && p.pitch <= 0.801);
        assert(std::abs(p.yaw) <= 0.901);
    }

    // Rate limiting
    auto stepped = goalkeeper::rateLimitedHeadPose({0.0, 0.0}, {1.0, 1.0}, 0.1, 0.8, 1.2);
    assert(std::abs(stepped.pitch - 0.08) < kEps);
    assert(std::abs(stepped.yaw - 0.12) < kEps);

    // Ball detection filter: rejects rear, outside-field, and sudden teleport jump
    goalkeeper::BallFilterConfig fcfg{};
    fcfg.field = FD_ADULTSIZE;
    fcfg.fieldFilterReady = true;
    fcfg.hasPreviousBall = true;
    fcfg.previousBallField = {-4.0, 0.0, 0.0};
    fcfg.previousBallAgeMsec = 50.0;
    fcfg.maxSampleJump = 0.80;
    fcfg.dynamicJumpFilterEnabled = true;
    fcfg.maxBallSpeed = 8.0;
    fcfg.jumpMargin = 0.08;

    GameObject rearBall{};
    rearBall.posToRobot = {-0.3, 0.1, 0.0};
    rearBall.posToField = {-6.8, 0.1, 0.0};
    rearBall.range = 0.32;
    rearBall.confidence = 95.0;

    GameObject jumpBall{};
    jumpBall.posToRobot = {5.0, 3.0, 0.0};
    jumpBall.posToField = {-1.5, 3.0, 0.0}; // 3.9m jump in 50ms -> rejected!
    jumpBall.range = 5.8;
    jumpBall.confidence = 90.0;

    GameObject validBall{};
    validBall.posToRobot = {2.4, 0.05, 0.0};
    validBall.posToField = {-4.15, 0.05, 0.0}; // 0.16m in 50ms -> allowed!
    validBall.range = 2.4;
    validBall.confidence = 80.0;

    auto out = goalkeeper::filterGoalkeeperBallDetections({rearBall, jumpBall, validBall}, fcfg);
    assert(out.rawBestIndex == 0 && out.rawBehind);
    assert(out.rejectedBehindCount == 1);
    assert(out.rejectedJumpCount == 1);
    assert(out.acceptedBestIndex == 2);
}

void testControlAndSkillFallback()
{
    // Asymmetric T1/K1 velocity clamping (vx in [-0.5, 1.0], vy in [-0.5, 0.5])
    goalkeeper::BlockShotControlInput bci{};
    bci.targetInRobot = {-1.0, 0.6, 0.0};
    bci.ballYawInRobot = 0.4;
    bci.targetTimeSec = 0.35;
    bci.vxLimit = 0.70;
    bci.vxMinLimit = -0.50;
    bci.vyLimit = 0.50;
    bci.vthetaLimit = 1.00;
    bci.urgentTimeSec = 0.60;
    bci.urgentLateralError = 0.15;
    bci.urgentVxLimit = 0.40;
    bci.urgentVyLimit = 0.50;
    bci.urgentVthetaLimit = 0.0;

    auto out = goalkeeper::computeBlockShotVelocity(bci);
    assert(out.urgentOverride);
    assert(out.cmd.vx >= -0.50 - kEps && out.cmd.vx <= 0.40 + kEps);
    assert(std::abs(out.cmd.vy - 0.50) < kEps);
    assert(std::abs(out.cmd.vtheta) < kEps);

    // Skill fallback when visual_kick unavailable (501)
    std::string reason;
    assert(goalkeeper::resolveEffectiveKickType("visual", false, &reason) == "default");
    assert(!reason.empty());
    assert(goalkeeper::resolveEffectiveKickType("visual", true, &reason) == "visual");
}

void testCoordinatorTeammateBall()
{
    goalkeeper::TeammateBallFilterConfig cfg{};
    cfg.selfPose = {-6.5, 0.0, 0.0};
    cfg.field = FD_ADULTSIZE;
    cfg.fieldFilterReady = true;
    cfg.maxObservationAgeMsec = 500.0;
    cfg.minConfidence = 65.0;
    cfg.localProximityThreshold = 1.5;

    goalkeeper::TeammateBallCandidate lowConf{};
    lowConf.playerId = 2; lowConf.isAlive = true; lowConf.ballDetected = true;
    lowConf.ballConfidence = 50.0; lowConf.observationAgeMsec = 50.0;
    lowConf.ballPosToField = {0.0, 0.0, 0.0};

    goalkeeper::TeammateBallCandidate stale{};
    stale.playerId = 3; stale.isAlive = true; stale.ballDetected = true;
    stale.ballConfidence = 95.0; stale.observationAgeMsec = 900.0;
    stale.ballPosToField = {0.0, 0.0, 0.0};

    goalkeeper::TeammateBallCandidate good{};
    good.playerId = 4; good.isAlive = true; good.ballDetected = true;
    good.ballConfidence = 88.0; good.ballRange = 2.0; good.observationAgeMsec = 80.0;
    good.ballPosToField = {1.0, -1.0, 0.0};

    auto sel = goalkeeper::selectGoalkeeperTeammateBall({lowConf, stale, good}, cfg);
    assert(sel.found);
    assert(sel.providerId == 4);
    assert(sel.rejectedConfidenceCount == 1);
}

} // namespace

int main()
{
    testBisectorPositioning();
    testDecisionPolicy();
    testBallPredictionAndForwardIntercept();
    testPerceptionAndHeadScan();
    testControlAndSkillFallback();
    testCoordinatorTeammateBall();
    std::cout << "All goalkeeper policy unit tests PASSED." << std::endl;
    return 0;
}
