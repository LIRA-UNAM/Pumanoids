#include "goalkeeper/bt_helpers.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "brain.h"
#include "brain_tree.h"
#include "goalkeeper/goalkeeper_manager.h"
#include "utils/math.h"

namespace {

double safeAgeMsec(const rclcpp::Time &now, const rclcpp::Time &then)
{
    if (then.nanoseconds() <= 0 || now.get_clock_type() != then.get_clock_type()) {
        return std::numeric_limits<double>::infinity();
    }
    return (now - then).nanoseconds() / 1e6;
}

void sendRateLimitedHeadCommand(Brain *brain,
                                double targetPitch,
                                double targetYaw,
                                double maxPitchRate,
                                double maxYawRate,
                                bool useFilter)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();
    const auto now = brain->get_clock()->now();

    const double yawLeft = cfg.cameraFrontOnlyEnabled
        ? std::min(cfg.headYawLimitLeft, cfg.cameraTrackingYawLimit)
        : cfg.headYawLimitLeft;
    const double yawRight = cfg.cameraFrontOnlyEnabled
        ? std::max(cfg.headYawLimitRight, -cfg.cameraTrackingYawLimit)
        : cfg.headYawLimitRight;

    goalkeeper::HeadPose clampedTarget = goalkeeper::clampHeadPose(
        {targetPitch, targetYaw},
        cfg.cameraPitchLimitUp,
        cfg.headPitchLimitDown,
        yawRight,
        yawLeft);

    if (!st.hasHeadCmd) {
        st.lastHeadCmdPitch = brain->data->headPitch;
        st.lastHeadCmdYaw = brain->data->headYaw;
        st.lastHeadCmdTime = now;
        st.hasHeadCmd = true;
    }

    const double dtSec = std::clamp(
        safeAgeMsec(now, st.lastHeadCmdTime) / 1000.0, 0.0, 0.25);
    if (dtSec < cfg.cameraCommandIntervalSec) {
        return;
    }

    goalkeeper::HeadPose next = clampedTarget;
    if (useFilter && cfg.cameraFilterTimeConstantSec > 1e-4 && dtSec > 1e-4) {
        const double alpha = 1.0 - std::exp(-dtSec / cfg.cameraFilterTimeConstantSec);
        next.pitch = st.lastHeadCmdPitch + alpha * (clampedTarget.pitch - st.lastHeadCmdPitch);
        next.yaw = st.lastHeadCmdYaw + alpha * (clampedTarget.yaw - st.lastHeadCmdYaw);
    }

    next = goalkeeper::rateLimitedHeadPose(
        {st.lastHeadCmdPitch, st.lastHeadCmdYaw},
        next,
        dtSec,
        maxPitchRate,
        maxYawRate);
    next = goalkeeper::clampHeadPose(
        next,
        cfg.cameraPitchLimitUp,
        cfg.headPitchLimitDown,
        yawRight,
        yawLeft);

    if (std::abs(next.pitch - st.lastHeadCmdPitch) < cfg.cameraMinCommandChange &&
        std::abs(next.yaw - st.lastHeadCmdYaw) < cfg.cameraMinCommandChange) {
        return;
    }

    st.lastHeadCmdPitch = next.pitch;
    st.lastHeadCmdYaw = next.yaw;
    st.lastHeadCmdTime = now;
    brain->client->moveHead(next.pitch, next.yaw);
}

void runGoalkeeperSerpentineScan(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();
    const auto now = brain->get_clock()->now();

    const auto waypoints = goalkeeper::goalkeeperBallScanWaypoints(
        cfg.cameraSearchPitchHigh,
        cfg.cameraSearchPitchMiddle,
        cfg.cameraSearchPitchLow,
        cfg.cameraSearchYawLimit);
    auto eval = [&](double phase) {
        return goalkeeper::closedWaypointPose(waypoints, phase);
    };

    const double dtMs = safeAgeMsec(now, st.lastScanTickTime);
    if (!st.scanActive || !std::isfinite(dtMs) || dtMs > 500.0) {
        st.scanPhase = goalkeeper::nearestScanPhase(
            eval,
            {brain->data->headPitch, brain->data->headYaw},
            0.8,
            2.2);
        st.scanActive = true;
    } else {
        const double cycleMs = std::max(800.0, cfg.cameraSearchCycleMsec);
        st.scanPhase = goalkeeper::wrapPhase(st.scanPhase + std::max(0.0, dtMs) / cycleMs);
    }
    st.lastScanTickTime = now;
    st.cameraMode = "scan";

    const auto desired = eval(st.scanPhase);
    sendRateLimitedHeadCommand(
        brain,
        desired.pitch,
        desired.yaw,
        cfg.cameraSearchMaxPitchRate,
        cfg.cameraSearchMaxYawRate,
        false);
}

} // namespace

namespace goalkeeper {

NodeStatus tickBlockingPosition(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    const auto &st = gk->state();

    const bool localKnown = brain->tree->getEntry<bool>("ball_location_known");
    const bool tmReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const bool forceCentered = (st.decision == "find" || st.decision == "recover");

    BlockingPoseInput in{};
    in.field = brain->config->fieldDimensions;
    in.robotPose = brain->data->robotPoseToField;
    in.distToGoalline = cfg.blockingDistToGoalline;
    in.limitToGoalMouth = cfg.blockingLimitToGoalMouth;
    in.lateralMargin = cfg.blockingLateralMargin;
    in.forceCentered = forceCentered;

    if (localKnown) {
        in.ballField = brain->data->ball.posToField;
        in.ballReliable = true;
    } else if (tmReliable) {
        in.ballField = brain->data->tmBall.posToField;
        in.ballReliable = true;
    } else {
        in.ballReliable = false;
    }

    const BlockingPoseResult bp = computeBlockingPose(in);
    const Pose2D targetRobot = brain->data->field2robot(bp.targetPose);
    const double dist = std::hypot(
        bp.targetPose.x - in.robotPose.x,
        bp.targetPose.y - in.robotPose.y);

    BlockingControlInput ctrl{};
    ctrl.targetInRobot = targetRobot;
    ctrl.desiredHeadingErrorRad = bp.desiredHeadingErrorRad;
    ctrl.distToTarget = dist;
    ctrl.distTolerance = cfg.blockingDistTolerance;
    ctrl.thetaTolerance = cfg.blockingThetaTolerance;
    ctrl.positionGain = cfg.blockingPositionGain;
    ctrl.orientationGain = cfg.blockingOrientationGain;
    ctrl.vxLimit = std::min(cfg.blockingVxLimit, cfg.robotVxMax);
    ctrl.vxMinLimit = cfg.robotVxMin;
    ctrl.vyLimit = std::min(cfg.blockingVyLimit, cfg.robotVyLimit);
    ctrl.vthetaLimit = std::min(cfg.blockingVthetaLimit, cfg.robotVthetaLimit);

    const VelocityCommand cmd = computeBlockingVelocity(ctrl);
    brain->client->setVelocity(cmd.vx, cmd.vy, cmd.vtheta, false, false, false);
    return NodeStatus::SUCCESS;
}

NodeStatus tickCameraTrackBall(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();

    const bool directBall = brain->data->ballDetected;
    const bool localKnown = brain->tree->getEntry<bool>("ball_location_known");
    const bool tmReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");

    if (directBall) {
        st.scanActive = false;
        st.cameraMode = "track_vision";

        const double xCenter = brain->config->camPixX / 2.0;
        const double yCenter = brain->config->camPixY / 2.0;
        const double ballX = 0.5 * (brain->data->ball.boundingBox.xmin + brain->data->ball.boundingBox.xmax);
        const double ballY = 0.5 * (brain->data->ball.boundingBox.ymin + brain->data->ball.boundingBox.ymax);
        const double deltaX = ballX - xCenter;
        const double deltaY = ballY - yCenter;

        const double exitTolX = brain->config->camPixX * cfg.cameraTrackToleranceRatio;
        const double exitTolY = brain->config->camPixY * cfg.cameraTrackToleranceRatio;
        const double enterTolX = exitTolX * cfg.cameraCenterToleranceFactor;
        const double enterTolY = exitTolY * cfg.cameraCenterToleranceFactor;

        if (st.trackingCentered) {
            if (std::abs(deltaX) < exitTolX && std::abs(deltaY) < exitTolY) {
                return NodeStatus::SUCCESS;
            }
            st.trackingCentered = false;
        } else if (std::abs(deltaX) < enterTolX && std::abs(deltaY) < enterTolY) {
            st.trackingCentered = true;
            return NodeStatus::SUCCESS;
        }

        const double deltaYaw = (deltaX / std::max(1.0, brain->config->camPixX)) * brain->config->camAngleX;
        const double deltaPitch = (deltaY / std::max(1.0, brain->config->camPixY)) * brain->config->camAngleY;
        const double targetPitch = brain->data->headPitch + deltaPitch;
        const double targetYaw = brain->data->headYaw - deltaYaw;
        sendRateLimitedHeadCommand(
            brain, targetPitch, targetYaw, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
        return NodeStatus::SUCCESS;
    }

    st.trackingCentered = false;

    // Mode 2: Local memory target (if frontal when front_only_enabled)
    if (localKnown) {
        const auto &b = brain->data->ball;
        if (!cfg.cameraFrontOnlyEnabled ||
            isObjectInFrontSector(b.posToRobot, b.yawToRobot, cfg.cameraTrackingYawLimit)) {
            st.scanActive = false;
            st.cameraMode = "track_local_memory";
            sendRateLimitedHeadCommand(
                brain, b.pitchToRobot, b.yawToRobot, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
            return NodeStatus::SUCCESS;
        }
    }

    // Mode 3: Teammate ball hint (guides attention only)
    if (tmReliable && cfg.cameraUseTeammateBallHint) {
        const auto &tb = brain->data->tmBall;
        if (!cfg.cameraFrontOnlyEnabled ||
            isObjectInFrontSector(tb.posToRobot, tb.yawToRobot, cfg.cameraTrackingYawLimit)) {
            st.scanActive = false;
            st.cameraMode = "track_team_hint";
            sendRateLimitedHeadCommand(
                brain, tb.pitchToRobot, tb.yawToRobot, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
            return NodeStatus::SUCCESS;
        }
    }

    // Mode 4: Ball is behind or outside frontal sector -> serpentine recovery scan.
    runGoalkeeperSerpentineScan(brain);
    return NodeStatus::SUCCESS;
}

NodeStatus tickCameraFindBall(Brain *brain)
{
    if (brain->data->ballDetected) {
        return NodeStatus::SUCCESS;
    }
    runGoalkeeperSerpentineScan(brain);
    return NodeStatus::SUCCESS;
}

NodeStatus tickReadyPosition(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    const Pose2D ready = computeReadyPose(brain->config->fieldDimensions, cfg.readyDistToGoalline);
    brain->client->moveToPoseOnField2(
        ready.x,
        ready.y,
        ready.theta,
        cfg.readyLongRangeThreshold,
        cfg.readyTurnThreshold,
        std::min(cfg.readyVxLimit, cfg.robotVxMax),
        std::min(cfg.readyVyLimit, cfg.robotVyLimit),
        std::min(cfg.readyVthetaLimit, cfg.robotVthetaLimit),
        cfg.readyDistTolerance,
        cfg.readyDistTolerance,
        cfg.readyThetaTolerance,
        cfg.readyAvoidObstacles);
    return NodeStatus::SUCCESS;
}

} // namespace goalkeeper

NodeStatus GoalieDecide::tick()
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();
    const auto now = brain->get_clock()->now();

    const bool directBall = brain->data->ballDetected;
    const bool localKnown = brain->tree->getEntry<bool>("ball_location_known");
    const bool tmReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const double localAgeMs = gk->localBallAgeMsec(now);

    const bool recentDirectObs =
        directBall || (std::isfinite(localAgeMs) && localAgeMs <= cfg.perceptionLocalBallMaxAgeMsec);

    const double rawAgeMs = safeAgeMsec(now, st.rawBall.timePoint);
    const bool recentBehindBall =
        st.rawBall.behind &&
        std::isfinite(rawAgeMs) &&
        rawAgeMs <= cfg.perceptionBehindBallHoldMsec &&
        st.rawBall.range <= cfg.perceptionBehindBallRecoveryRange;

    const bool recentCloseBallLoss =
        !directBall &&
        !recentBehindBall &&
        std::isfinite(localAgeMs) &&
        localAgeMs <= cfg.perceptionCloseBallHoldMsec &&
        std::isfinite(brain->data->ball.range) &&
        brain->data->ball.range <= cfg.perceptionCloseBallRange;

    // Clearance direction radially away from own goal center.
    const auto &fd = brain->config->fieldDimensions;
    const Point &refBall = localKnown ? brain->data->ball.posToField : brain->data->tmBall.posToField;
    const double ownGoalX = -fd.length / 2.0;
    const double clearanceDir = std::atan2(refBall.y, std::max(0.15, refBall.x - ownGoalX));
    brain->data->kickDir = clearanceDir;

    const double alignmentErr = toPInPI(clearanceDir - brain->data->robotBallAngleToField);
    const bool alignedForKick = std::abs(alignmentErr) < cfg.kickAlignmentTolerance;

    goalkeeper::ClaimBallInput claimIn{};
    claimIn.field = fd;
    claimIn.ballDetected = directBall;
    claimIn.ballRange = brain->data->ball.range;
    claimIn.ballField = brain->data->ball.posToField;
    claimIn.myCost = brain->data->tmMyCost;
    claimIn.maxBallRange = cfg.claimMaxBallRange;
    claimIn.maxCost = cfg.claimMaxCost;
    claimIn.extraDepth = cfg.claimExtraDepth;
    claimIn.lateralMargin = cfg.claimLateralMargin;
    const bool mayClaim = goalkeeper::canGoalkeeperClaimBall(claimIn);

    const bool closeBall =
        directBall &&
        std::isfinite(brain->data->ball.range) &&
        brain->data->ball.range <= cfg.perceptionCloseBallRange;

    std::string prevDecision;
    getInput("decision_in", prevDecision);

    goalkeeper::DecisionContext dctx{};
    dctx.incomingShot = cfg.predictionEnabled && st.predictionActiveThreat;
    dctx.recentDirectObservation = recentDirectObs;
    dctx.trustworthyBallPosition = localKnown || tmReliable;
    dctx.directBallDetected = directBall;
    dctx.recentBehindBall = recentBehindBall;
    dctx.recentCloseBallLoss = recentCloseBallLoss;
    dctx.closeBall = closeBall;
    dctx.alignedForKick = alignedForKick;
    dctx.mayClaimBall = mayClaim;
    dctx.postBlockClearance = st.postBlockClearance && directBall &&
                              std::isfinite(brain->data->ball.range) &&
                              brain->data->ball.range <= cfg.claimMaxBallRange;
    dctx.requireTeamLead = cfg.claimRequireTeamLead;
    dctx.teamLead = brain->data->tmImLead;
    dctx.autonomousNoComm = st.autonomousNoComm;
    dctx.guardOnlyMode = (cfg.mode == "guard");
    dctx.wasChasing = (prevDecision == "chase");
    dctx.ballRange = brain->data->ball.range;
    dctx.chaseThreshold = cfg.chaseThreshold;

    const goalkeeper::DecisionOutput decisionOut = goalkeeper::decide(dctx);
    const std::string decisionStr = goalkeeper::decisionToString(decisionOut.decision);

    st.recentDirectObservation = recentDirectObs;
    st.recentBehindBall = recentBehindBall;
    st.recentCloseBallLoss = recentCloseBallLoss;
    st.mayClaimBall = mayClaim;

    if (recentBehindBall) {
        st.perceptionState = "rear_recovery";
    } else if (recentCloseBallLoss) {
        st.perceptionState = "close_occlusion_hold";
    } else if (directBall) {
        st.perceptionState = "direct_front";
    } else if (localKnown) {
        st.perceptionState = "local_memory";
    } else if (tmReliable) {
        st.perceptionState = "team_hint";
    } else {
        st.perceptionState = "searching";
    }

    std::string kickFallbackReason;
    st.effectiveKickType = goalkeeper::resolveEffectiveKickType(
        cfg.kickType, st.skills.visualKickAvailable, &kickFallbackReason);
    brain->tree->setEntry<std::string>("goalie_kick_type", st.effectiveKickType);
    brain->tree->setEntry<std::string>("decision", decisionStr);
    setOutput("decision_out", decisionStr);

    const rclcpp::Time inputStamp =
        directBall && brain->data->ball.timePoint.nanoseconds() > 0
            ? brain->data->ball.timePoint
            : now;
    gk->onDecisionUpdated(decisionOut.decision, decisionOut.reason, inputStamp);
    return NodeStatus::SUCCESS;
}

NodeStatus GoalkeeperBlockShot::tick()
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();
    const auto now = brain->get_clock()->now();

    if (!cfg.predictionEnabled || !st.predictionActiveThreat) {
        gk->clearBlockTargetCache();
        brain->client->setVelocity(0.0, 0.0, 0.0, false, false, false);
        return NodeStatus::SUCCESS;
    }

    const auto &fd = brain->config->fieldDimensions;
    const double lateralLimit = goalkeeper::computeGoalLateralLimit(
        fd, cfg.blockingLimitToGoalMouth, cfg.blockingLateralMargin);

    auto &bt = st.blockTarget;
    Point2D targetField{st.interceptPoint.x, std::clamp(st.interceptPoint.y, -lateralLimit, lateralLimit)};
    double targetTimeSec = std::max(0.0, st.timeToInterceptSec);
    bool forwardActive = false;
    bool frontIntercept = false;
    double reachSpeed = std::clamp(
        st.measuredOdomSpeed * cfg.interceptMeasuredSpeedGain,
        cfg.interceptRobotSpeedMin,
        cfg.interceptRobotSpeedMax);

    const bool useCachedHold =
        !st.currentThreat &&
        st.heldThreat &&
        cfg.predictionFreezeTargetDuringHold &&
        bt.hasCachedTarget &&
        bt.cachedDeadline.nanoseconds() > 0 &&
        now.get_clock_type() == bt.cachedDeadline.get_clock_type() &&
        now <= bt.cachedDeadline;

    if (useCachedHold) {
        targetField = {bt.targetFieldX, bt.targetFieldY};
        targetTimeSec = std::max(0.0, (bt.cachedDeadline - now).nanoseconds() / 1e9);
        forwardActive = bt.forwardInterceptActive;
        frontIntercept = bt.frontIntercept;
        reachSpeed = bt.adaptiveReachSpeed;
        bt.targetSource = "cached_prediction";
    } else if (!st.currentThreat && st.heldThreat) {
        // Defensive line fallback during hold if no valid cached target exists.
        targetField = {st.blockLineX, std::clamp(st.interceptPoint.y, -lateralLimit, lateralLimit)};
        targetTimeSec = std::max(0.0, st.timeToInterceptSec);
        bt.targetSource = "defensive_fallback";
    } else {
        // Fresh threat: compute optional adaptive forward/diagonal interception.
        goalkeeper::ForwardInterceptInput fi{};
        fi.enabled = cfg.interceptEnabled;
        fi.robotPose = brain->data->robotPoseToField;
        fi.ballField = brain->data->ball.posToField;
        fi.lineIntercept = st.interceptPoint;
        fi.lineTimeToInterceptSec = st.timeToInterceptSec;
        fi.ballSpeed = st.lastPrediction.speed;
        fi.deceleration = cfg.predictionDeceleration;
        fi.measuredRobotSpeed = st.measuredOdomSpeed;
        fi.lateralLimit = lateralLimit;
        fi.maxForwardDistance = cfg.interceptMaxForwardDistance;
        fi.frontMaxForwardDistance = cfg.interceptFrontMaxForwardDistance;
        fi.frontMinForwardDistance = cfg.interceptFrontMinForwardDistance;
        fi.frontLateralThreshold = cfg.interceptFrontLateralThreshold;
        fi.minBallSeparation = cfg.interceptMinBallSeparation;
        fi.searchStep = cfg.interceptSearchStep;
        fi.robotSpeedMin = cfg.interceptRobotSpeedMin;
        fi.robotSpeedMax = cfg.interceptRobotSpeedMax;
        fi.measuredSpeedGain = cfg.interceptMeasuredSpeedGain;
        fi.safetyTimeSec = cfg.interceptSafetyTimeSec;

        const goalkeeper::ForwardInterceptResult fres = goalkeeper::computeForwardIntercept(fi);
        targetField = fres.targetField;
        targetTimeSec = fres.targetTimeSec;
        forwardActive = fres.forwardActive;
        frontIntercept = fres.frontIntercept;
        reachSpeed = fres.adaptiveReachSpeed;

        bt.targetSource = "current_prediction";
        bt.hasCachedTarget = true;
        bt.cachedDeadline = now + rclcpp::Duration::from_nanoseconds(
            static_cast<int64_t>(std::max(0.0, targetTimeSec) * 1e9));
    }

    const Pose2D targetRobot = brain->data->field2robot({targetField.x, targetField.y, 0.0});
    const double vxCap = forwardActive
        ? (frontIntercept ? cfg.interceptFrontVxLimit : cfg.interceptDiagonalVxLimit)
        : cfg.blockVxLimit;

    goalkeeper::BlockShotControlInput bci{};
    bci.targetInRobot = targetRobot;
    bci.ballYawInRobot = brain->data->ball.yawToRobot;
    bci.targetTimeSec = targetTimeSec;
    bci.forwardInterceptActive = forwardActive;
    bci.frontIntercept = frontIntercept;
    bci.positionGain = cfg.blockPositionGain;
    bci.reactionMarginSec = cfg.blockReactionMarginSec;
    bci.targetTolerance = cfg.blockTargetTolerance;
    bci.vxLimit = std::min(vxCap, cfg.robotVxMax);
    bci.vxMinLimit = cfg.robotVxMin;
    bci.vyLimit = std::min(cfg.blockVyLimit, cfg.robotVyLimit);
    bci.vthetaLimit = std::min(cfg.blockVthetaLimit, cfg.robotVthetaLimit);
    bci.urgentTimeSec = cfg.blockUrgentTimeSec;
    bci.urgentLateralError = cfg.blockUrgentLateralError;
    bci.urgentVxLimit = cfg.blockUrgentVxLimit;
    bci.urgentVyLimit = cfg.blockUrgentVyLimit;
    bci.urgentVthetaLimit = cfg.blockUrgentVthetaLimit;

    const goalkeeper::BlockShotControlOutput bco = goalkeeper::computeBlockShotVelocity(bci);

    bt.active = true;
    bt.forwardInterceptActive = forwardActive;
    bt.frontIntercept = frontIntercept;
    bt.urgentBlock = bco.urgentOverride;
    bt.adaptiveReachSpeed = reachSpeed;
    bt.targetFieldX = targetField.x;
    bt.targetFieldY = targetField.y;
    bt.targetRobotX = targetRobot.x;
    bt.targetRobotY = targetRobot.y;
    bt.targetTimeSec = targetTimeSec;

    brain->client->setVelocity(
        bco.cmd.vx,
        bco.cmd.vy,
        bco.cmd.vtheta,
        false,
        cfg.blockApplyMinVelocity,
        false);
    return NodeStatus::SUCCESS;
}
