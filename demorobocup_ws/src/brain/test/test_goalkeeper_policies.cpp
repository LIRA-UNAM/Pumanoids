#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "freekick_policy.h"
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

    // Momentum-aware lateral braking: if already translating toward target within
    // stopping distance (0.22 s * |measuredVy|), zero vy so the robot plants cleanly
    // instead of overshooting across the ball ray.
    bci.targetInRobot = {0.0, 0.09, 0.0};
    bci.urgentLateralError = 0.035;
    bci.measuredVy = 0.50;
    auto outBraked = goalkeeper::computeBlockShotVelocity(bci);
    assert(std::abs(outBraked.cmd.vy) < kEps);
    // Starting from rest (measuredVy == 0) keeps full urgentVyLimit by default (shortStepVyScale=1.0).
    bci.measuredVy = 0.0;
    auto outRest = goalkeeper::computeBlockShotVelocity(bci);
    assert(std::abs(outRest.cmd.vy - 0.50) < kEps);
    // When precision shin-step damping is enabled (shortStepVyScale=0.62), short steps moderate vy.
    bci.shortStepVyScale = 0.62;
    auto outScaled = goalkeeper::computeBlockShotVelocity(bci);
    assert(std::abs(outScaled.cmd.vy - 0.62 * 0.50) < kEps);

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

void testImmEkfAndDeflection()
{
    goalkeeper::PredictionConfig pcfg{};
    pcfg.blockLineX = -6.5;
    pcfg.goalHalfWidth = 1.2;
    pcfg.goalMargin = 0.15;
    pcfg.deceleration = 0.50;
    pcfg.minSamples = 3;
    pcfg.minSpanSec = 0.06;

    goalkeeper::ImmFilterConfig immCfg{};
    immCfg.deceleration = 0.50;

    goalkeeper::ImmBallTracker tracker;
    // Phase 1: Straight diagonal shot toward left post (+Y)
    double t = 0.0;
    double x = -2.0;
    double y = -0.35;
    double vx = -2.5;
    double vy = +0.75;
    for (int i = 0; i < 10; ++i) {
        tracker.update(t, x, y, std::hypot(x + 6.5, y), false, immCfg);
        t += 0.05;
        x += vx * 0.05;
        y += vy * 0.05;
    }
    double stdY = 0.0;
    auto pred1 = tracker.predictTrajectory(pcfg, immCfg, &stdY);
    assert(pred1.valid && pred1.threatensGoal);
    assert(pred1.interceptY > 0.30);
    assert(stdY < 0.95);

    // Phase 2: Sudden mid-flight deflection toward right post (-Y)
    vx = -2.4;
    vy = -0.95;
    for (int i = 0; i < 6; ++i) {
        t += 0.05;
        x += vx * 0.05;
        y += vy * 0.05;
        tracker.update(t, x, y, std::hypot(x + 6.5, y), false, immCfg);
    }
    auto pred2 = tracker.predictTrajectory(pcfg, immCfg, &stdY);
    assert(pred2.valid);
    assert(pred2.velocityY < -0.35);
    assert(pred2.interceptY < pred1.interceptY - 0.50);
    assert(tracker.maneuverProbability() > 0.15);
}

void testMonocularAerialCorrection()
{
    goalkeeper::MonocularAerialConfig acfg{};
    acfg.enabled = true;
    acfg.camPixX = 640.0;
    acfg.camPixY = 480.0;
    acfg.camAngleXRad = 62.0 * M_PI / 180.0;
    acfg.camAngleYRad = 48.0 * M_PI / 180.0;
    acfg.cameraHeightZ = 1.05;
    acfg.ballDiameterM = 0.22;

    // BoundingBox fields are {xmin, xmax, ymin, ymax}
    // Ground ball at 3.0m -> apparent diameter ~39 px, scale ratio ~1.0 -> should NOT trigger aerial correction
    BoundingBox gndBox{300.0, 339.0, 220.0, 259.0};
    auto gndRes = goalkeeper::correctMonocularAerialBall(gndBox, {3.0, 0.0, 0.11}, acfg);
    assert(!gndRes.corrected);

    // K1 wide-FOV ground ball at 3.0m with +4px YOLO box padding (~24px vs ~19px true)
    // must NOT falsely trigger aerial correction (prevents IMM vx sign flip on flat ground shots).
    goalkeeper::MonocularAerialConfig k1cfg = acfg;
    k1cfg.fxOverride = 277.45;
    k1cfg.fyOverride = 252.98;
    k1cfg.cameraHeightZ = 0.80;
    BoundingBox k1PaddedGndBox{300.0, 326.0, 220.0, 244.0};
    auto k1GndRes = goalkeeper::correctMonocularAerialBall(k1PaddedGndBox, {3.0, 0.0, 0.11}, k1cfg);
    assert(!k1GndRes.corrected);

    // Airborne ball at real x=2.2m, z=0.60m -> ground projection pushes it to ~4.6m,
    // while apparent diameter at 2.2m is ~53 px -> scale ~0.48 -> should detect aerial and shrink range!
    BoundingBox airBox{293.0, 346.0, 213.0, 266.0};
    auto airRes = goalkeeper::correctMonocularAerialBall(airBox, {4.6, 0.4, 0.11}, acfg);
    assert(airRes.corrected);
    assert(airRes.estimatedZ > 0.40 && airRes.estimatedZ < 0.85);
    assert(airRes.correctedRobotX > 1.7 && airRes.correctedRobotX < 2.8);

    // Partial/clipped bbox near image border must NOT be rescaled (truncated width/height corrupts r_size).
    BoundingBox clippedBox{2.0, 48.0, 213.0, 266.0};
    auto clippedRes = goalkeeper::correctMonocularAerialBall(clippedBox, {4.6, 0.4, 0.11}, acfg);
    assert(!clippedRes.corrected);
    assert(std::abs(clippedRes.correctedRobotX - 4.6) < kEps);

    // Verify no double-rescaling when vision_node already supplied 3D aerial projection (z > 0.25 m):
    // goalkeeper_manager.cpp skips correctMonocularAerialBall whenever posToRobot.z > 0.25, AND even
    // if passed an already-scaled 3D point with matching apparent bbox, s ~= 1.0 so it is not rescaled again.
    BoundingBox alreadyAirBox{293.0, 346.0, 213.0, 266.0};
    auto secondPass = goalkeeper::correctMonocularAerialBall(
        alreadyAirBox, {airRes.correctedRobotX, airRes.correctedRobotY, airRes.estimatedZ}, acfg);
    assert(!secondPass.corrected);
}

void testApproachingBallPendingInDecision()
{
    goalkeeper::DecisionContext ctx{};
    ctx.trustworthyBallPosition = true;
    ctx.directBallDetected = true;
    ctx.mayClaimBall = true;
    ctx.autonomousNoComm = true;
    ctx.ballRange = 2.0;
    ctx.chaseThreshold = 1.1;
    ctx.approachingBallPending = true;

    auto out = goalkeeper::decide(ctx);
    assert(out.decision == goalkeeper::Decision::Retreat);
    assert(out.reason == "awaiting_shot_confirmation");

    // Once closeBall is true, close-control clearance still takes precedence.
    ctx.closeBall = true;
    ctx.alignedForKick = true;
    auto outClose = goalkeeper::decide(ctx);
    assert(outClose.decision == goalkeeper::Decision::Kick);
}

void testAnisotropicDiagonalCutoffAndUrgentOverride()
{
    // Cross-body diagonal from right wing (-2.0, -2.0) to far left post (-6.5, +0.90)
    // Standing robot at (-6.5, 0.0) cannot pure-strafe +0.90m in 1.1s, but stepping
    // forward +1.2m cuts the ray near y=+0.12m using vx_max.
    goalkeeper::ForwardInterceptInput fi{};
    fi.enabled = true;
    fi.robotPose = {-6.50, 0.0, 0.0};
    fi.ballField = {-2.0, -2.0, 0.11};
    fi.lineIntercept = {-6.50, 0.90};
    fi.lineTimeToInterceptSec = 1.15;
    fi.ballSpeed = 4.5;
    fi.deceleration = 0.50;
    fi.measuredRobotSpeed = 0.0; // standing still at shot release!
    fi.lateralLimit = 1.45;
    fi.maxForwardDistance = 1.30;
    fi.robotSpeedMin = 0.35;
    fi.robotSpeedMax = 0.90;
    fi.safetyTimeSec = 0.08;

    auto fres = goalkeeper::computeForwardIntercept(fi);
    assert(fres.forwardActive);
    assert(fres.targetField.x > -6.0);
    assert(std::abs(fres.targetField.y) < 0.65);

    // During forward diagonal cut-off with high lateral demand, urgent override should
    // zero vtheta while preserving forward vx to narrow the angle.
    goalkeeper::BlockShotControlInput bci{};
    bci.targetInRobot = {0.95, 0.55, 0.0};
    bci.ballYawInRobot = -0.50;
    bci.targetTimeSec = 1.05; // > urgentTimeSec (0.60), but lateral demand is > 65% of vyLimit
    bci.forwardInterceptActive = true;
    bci.vxLimit = 0.95;
    bci.vxMinLimit = -0.50;
    bci.vyLimit = 0.50;
    bci.vthetaLimit = 1.00;
    bci.urgentTimeSec = 0.60;
    bci.urgentLateralError = 0.15;
    bci.urgentVxLimit = 0.40;
    bci.urgentVyLimit = 0.50;
    bci.urgentVthetaLimit = 0.0;

    auto bco = goalkeeper::computeBlockShotVelocity(bci);
    assert(bco.urgentOverride);
    assert(bco.cmd.vx > 0.70);
    assert(std::abs(bco.cmd.vy - 0.50) < kEps);
    assert(std::abs(bco.cmd.vtheta) < kEps);

    // Urgent lateral override outside targetTolerance commands full urgentVyLimit by default
    // (shortStepVyScale=1.0), and moderates short steps (< 0.22 m) only when requested.
    goalkeeper::BlockShotControlInput bciNear = bci;
    bciNear.forwardInterceptActive = false;
    bciNear.targetInRobot = {0.0, 0.07, 0.0};
    bciNear.targetTimeSec = 0.45;
    bciNear.targetTolerance = 0.05;
    bciNear.positionGain = 2.50;
    bciNear.vyLimit = 1.10;
    bciNear.urgentVyLimit = 1.10;
    bciNear.urgentLateralError = 0.05;
    auto bcoNear = goalkeeper::computeBlockShotVelocity(bciNear);
    assert(bcoNear.urgentOverride);
    assert(std::abs(bcoNear.cmd.vy - 1.10) < kEps);
    assert(std::abs(bcoNear.cmd.vtheta) < kEps);

    bciNear.shortStepVyScale = 0.62;
    auto bcoShort = goalkeeper::computeBlockShotVelocity(bciNear);
    assert(bcoShort.urgentOverride);
    assert(std::abs(bcoShort.cmd.vy - 0.62 * 1.10) < kEps);
    bciNear.targetInRobot = {0.0, 0.25, 0.0};
    auto bcoWide = goalkeeper::computeBlockShotVelocity(bciNear);
    assert(bcoWide.urgentOverride);
    assert(std::abs(bcoWide.cmd.vy - 1.10) < kEps);
    assert(std::abs(bcoWide.cmd.vtheta) < kEps);
}

void testGoalkeeperOutletPassVsCommLoss()
{
    freekick_policy::Field field{14.0, 9.0};
    const freekick_policy::Point ball{-6.2, 0.0};
    // Open wide striker on left wing vs blocked central striker -> selects wide open striker.
    const std::vector<freekick_policy::SetPlayTeammate> tms = {
        {2, {-2.5, 0.0}, true, true},
        {3, {-2.2, 2.8}, true, true},
    };
    const std::vector<freekick_policy::Point> opps = {{-4.0, 0.0}};
    const auto outlet = freekick_policy::chooseGoalKickPassTarget(ball, 1, tms, opps, field);
    assert(outlet.found && outlet.isPassToTeammate);
    assert(outlet.receiverId == 3);
    assert(outlet.target.y > 2.0);

    // Communication loss (no live teammates) -> returns !found so goalkeeper
    // degrades autonomously to radial forward clearance without blocking.
    const std::vector<freekick_policy::SetPlayTeammate> deadTms = {
        {2, {-2.5, 0.0}, false, true},
    };
    const auto noComm = freekick_policy::chooseGoalKickPassTarget(ball, 1, deadTms, opps, field);
    assert(!noComm.found);
}

void testSightlinePeekAndObstacleRepulsion()
{
    // 1. Robot standing directly on sightline between GK and ball -> peek laterally
    goalkeeper::BlockingPoseInput in{};
    in.field = FD_KIDSIZE;
    in.robotPose = {-3.65, 0.0, 0.0};
    in.distToGoalline = 0.85;
    in.limitToGoalMouth = true;
    in.lateralMargin = 0.18;
    in.ballReliable = true;
    in.ballField = {0.0, 0.0, 0.11};
    in.blockingRobots = {{-2.20, 0.02}};

    auto rPeek = goalkeeper::computeBlockingPose(in);
    assert(rPeek.sightlinePeekApplied);
    assert(std::abs(rPeek.targetPose.y) >= 0.25);
    assert(std::abs(rPeek.targetPose.y) <= FD_KIDSIZE.goalWidth / 2.0 + 0.18 + kEps);
    assert(!goalkeeper::isSegmentOccludedByAnyRobot(
        {rPeek.blockLineX, rPeek.targetPose.y}, {0.0, 0.0}, in.blockingRobots, 0.30, 0.35, 3.20, 0.28));

    // Robot off to the side does not trigger unnecessary peek
    in.blockingRobots = {{-2.20, 1.50}};
    auto rClear = goalkeeper::computeBlockingPose(in);
    assert(!rClear.sightlinePeekApplied);
    assert(std::abs(rClear.targetPose.y) < kEps);

    // 2. Goal-box obstacle repulsion avoids walking into nearby robot without backing into net
    Pose2D gkPose{-4.14, 0.0, 0.0};
    std::vector<Point2D> nearby = {{-3.76, 0.0}}; // 0.38 m straight ahead
    goalkeeper::VelocityCommand rawCmd{0.60, 0.0, 0.0};
    auto safeCmd = goalkeeper::applyGoalkeeperObstacleRepulsion(
        rawCmd, gkPose, nearby, FD_KIDSIZE, 0.62, 0.80, -0.50, 0.80, 1.00);
    // Near own goal line (ownGoalX + 0.36 = -4.14): never push backward into net (vx >= 0),
    // and add lateral sidestep to clear the blocker.
    assert(safeCmd.vx >= -1e-6);
    assert(std::abs(safeCmd.vy) > 0.05);
}

void testLostBallPostBiasAndFocusedReacquire()
{
    goalkeeper::BlockingPoseInput in{};
    in.field = FD_KIDSIZE;
    in.robotPose = {-3.65, 0.0, 0.0};
    in.distToGoalline = 0.85;
    in.limitToGoalMouth = true;
    in.lateralMargin = 0.18;
    in.forceCentered = true;
    in.ballReliable = false;
    in.hasLastKnownBall = true;
    in.lastKnownBallField = {-1.5, 2.2, 0.11};
    in.lastKnownBallBlend = 0.55;

    auto rBias = goalkeeper::computeBlockingPose(in);
    assert(rBias.centeredFallback);
    assert(rBias.targetPose.y > 0.15);
    assert(rBias.targetPose.theta > 0.05);

    // When blend decays to 0, returns cleanly to center (blockLineX, 0, 0)
    in.lastKnownBallBlend = 0.0;
    auto rCenter = goalkeeper::computeBlockingPose(in);
    assert(std::abs(rCenter.targetPose.y) < kEps);
    assert(std::abs(rCenter.targetPose.theta) < kEps);

    // Focused reacquire sweep stays centered around last-seen yaw within yaw limits
    auto p0 = goalkeeper::computeFocusedSearchHeadPose(0.55, 0.0, -0.14, 0.20, 0.90, 0.45, 1.15);
    auto pQ = goalkeeper::computeFocusedSearchHeadPose(0.55, 1.15 * 0.25, -0.14, 0.20, 0.90, 0.45, 1.15);
    auto p3Q = goalkeeper::computeFocusedSearchHeadPose(0.55, 1.15 * 0.75, -0.14, 0.20, 0.90, 0.45, 1.15);
    assert(std::abs(p0.yaw - 0.55) < kEps);
    assert(pQ.yaw <= 0.90 + kEps && pQ.yaw > p0.yaw);
    assert(p3Q.yaw < p0.yaw && p3Q.yaw >= 0.05);
}

void testBlindTeammateCloseBallAndTeamAssistedShot()
{
    goalkeeper::TeammateBallFilterConfig cfg{};
    cfg.selfPose = {-3.65, 0.0, 0.0};
    cfg.field = FD_KIDSIZE;
    cfg.fieldFilterReady = true;
    cfg.localProximityThreshold = 1.50;
    cfg.blindProximityFloor = 0.25;

    std::vector<goalkeeper::TeammateBallCandidate> cands = {
        {2, true, true, true, 85.0, 1.5, 40.0, {-2.65, 0.20, 0.11}}, // 1.02 m from GK
    };

    // When local ball is known, close teammate report is ignored (local wins)
    cfg.bypassProximityWhenLocalUnknown = false;
    auto selKnown = goalkeeper::selectGoalkeeperTeammateBall(cands, cfg);
    assert(!selKnown.found);

    // When GK is blind (e.g. occluded by a front robot), close teammate report is accepted
    cfg.bypassProximityWhenLocalUnknown = true;
    auto selBlind = goalkeeper::selectGoalkeeperTeammateBall(cands, cfg);
    assert(selBlind.found);
    assert(selBlind.providerId == 2);
    assert(selBlind.fromDirectDetection);

    // Decision policy: occluded GK triggers BlockShot on team-assisted shot
    goalkeeper::DecisionContext dctx{};
    dctx.directBallDetected = false;
    dctx.trustworthyBallPosition = true;
    dctx.teamAssistedShot = true;
    auto dOut = goalkeeper::decide(dctx);
    assert(dOut.decision == goalkeeper::Decision::BlockShot);
    assert(dOut.reason == "team_assisted_shot");

    // Safety: rear ball recovery still takes precedence over team-assisted shot
    dctx.recentBehindBall = true;
    assert(goalkeeper::decide(dctx).decision == goalkeeper::Decision::Recover);
}

void testPartialOcclusionAndShotDropoutBridge()
{
    // 1. Partial bbox overlap detection (suppresses false aerial scale on clipped balls)
    BoundingBox ballBox{300.0, 330.0, 220.0, 250.0};
    std::vector<BoundingBox> overlapRobots = {{280.0, 320.0, 160.0, 340.0}};
    assert(goalkeeper::isBoundingBoxOccludedByAny(ballBox, overlapRobots, 0.25));
    std::vector<BoundingBox> separateRobots = {{100.0, 180.0, 160.0, 340.0}};
    assert(!goalkeeper::isBoundingBoxOccludedByAny(ballBox, separateRobots, 0.25));

    // 2. Ray occlusion ignores kicker standing directly at the ball, detects mid-ray blocker
    assert(goalkeeper::isSegmentOccludedByAnyRobot({-3.65, 0.0}, {0.5, 0.0}, {{-1.8, 0.10}}, 0.32));
    assert(!goalkeeper::isSegmentOccludedByAnyRobot({-3.65, 0.0}, {0.5, 0.0}, {{0.45, 0.0}}, 0.32));

    // 3. IMM-EKF bridges a 0.65 s mid-flight occlusion dropout without resetting
    goalkeeper::ImmBallTracker tracker;
    goalkeeper::ImmFilterConfig immCfg{};
    immCfg.deceleration = 0.50;
    immCfg.resetGapSec = 1.15;
    goalkeeper::PredictionConfig pcfg{};
    pcfg.blockLineX = -3.65;
    pcfg.goalHalfWidth = 1.30;
    pcfg.goalMargin = 0.15;
    pcfg.minSamples = 2;
    pcfg.minSpanSec = 0.025;
    pcfg.minSpeed = 0.85;
    pcfg.minTowardGoalSpeed = 0.65;
    pcfg.deceleration = 0.50;

    // 3 pre-occlusion frames of a diagonal shot (vx=-3.2, vy=+0.45) from x=0.5, y=-0.10
    double t = 10.0;
    double x = 0.50, y = -0.10;
    const double vx = -3.20, vy = 0.45;
    for (int i = 0; i < 3; ++i) {
        tracker.update(t, x, y, std::hypot(x + 3.65, y), false, immCfg);
        t += 0.08;
        x += vx * 0.08;
        y += vy * 0.08;
    }
    // 0.65 s complete occlusion behind a defender robot
    t += 0.57;
    x += vx * 0.57;
    y += vy * 0.57;
    // First reappearance frame -> must immediately yield accurate threat without reset
    tracker.update(t, x, y, std::hypot(x + 3.65, y), false, immCfg);
    double stdY = 0.0;
    auto pred = tracker.predictTrajectory(pcfg, immCfg, &stdY);
    assert(pred.threatensGoal);
    // True linear intercept: y0 + (vy/vx)*(-3.65 - 0.50) = -0.10 + (0.45/-3.20)*(-4.15) = +0.483 m
    assert(std::abs(pred.interceptY - 0.483) < 0.18);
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
    testImmEkfAndDeflection();
    testMonocularAerialCorrection();
    testApproachingBallPendingInDecision();
    testAnisotropicDiagonalCutoffAndUrgentOverride();
    testGoalkeeperOutletPassVsCommLoss();
    testSightlinePeekAndObstacleRepulsion();
    testLostBallPostBiasAndFocusedReacquire();
    testBlindTeammateCloseBallAndTeamAssistedShot();
    testPartialOcclusionAndShotDropoutBridge();
    std::cout << "All goalkeeper policy unit tests PASSED." << std::endl;
    return 0;
}
