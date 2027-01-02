#include "goalkeeper/bt_helpers.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "brain.h"
#include "brain_tree.h"
#include "freekick_policy.h"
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
    const auto now = brain->monotonicNow();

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

    const double rawDtMs = safeAgeMsec(now, st.lastHeadCmdTime);
    if (std::isfinite(rawDtMs) && rawDtMs < -1.0) {
        st.lastHeadCmdTime = now;
    }
    const double dtSec = std::clamp(
        std::max(0.0, rawDtMs) / 1000.0, 0.0, 0.25);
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
    const auto now = brain->monotonicNow();

    const auto waypoints = goalkeeper::goalkeeperBallScanWaypoints(
        cfg.cameraSearchPitchHigh,
        cfg.cameraSearchPitchMiddle,
        cfg.cameraSearchPitchLow,
        cfg.cameraSearchYawLimit);
    auto eval = [&](double phase) {
        return goalkeeper::closedWaypointPose(waypoints, phase);
    };

    const double dtMs = safeAgeMsec(now, st.lastScanTickTime);
    if (!st.scanActive || !std::isfinite(dtMs) || dtMs < 0.0 || dtMs > 500.0) {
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
    const auto now = brain->monotonicNow();
    const double lastBallAgeMs = st.hasLastValidBall
        ? safeAgeMsec(now, st.lastValidBallTime)
        : std::numeric_limits<double>::infinity();
    // If the goalkeeper lost direct ball sight specifically because a robot is standing
    // directly on the sightline to the last valid ball, keep sightline peek active
    // instead of retreating back to center behind the blocking robot.
    const bool occludedFindPeek =
        (st.decision == "find") &&
        st.hasLastValidBall &&
        st.sightlineOccluded &&
        std::isfinite(lastBallAgeMs) &&
        lastBallAgeMs >= 0.0 &&
        lastBallAgeMs <= 4500.0;
    const bool forceCentered = (st.decision == "recover") ||
                               (st.decision == "find" && !occludedFindPeek);

    BlockingPoseInput in{};
    in.field = brain->config->fieldDimensions;
    in.robotPose = brain->data->robotPoseToField;
    in.distToGoalline = cfg.blockingDistToGoalline;
    in.limitToGoalMouth = cfg.blockingLimitToGoalMouth;
    in.lateralMargin = cfg.blockingLateralMargin;
    in.forceCentered = forceCentered;
    in.blockingRobots = gk->collectBlockingRobotsField();

    if (localKnown) {
        in.ballField = brain->data->ball.posToField;
        in.ballReliable = true;
    } else if (tmReliable) {
        in.ballField = brain->data->tmBall.posToField;
        in.ballReliable = true;
    } else if (occludedFindPeek) {
        in.ballField = st.lastValidBallField;
        in.ballReliable = true;
    } else {
        in.ballReliable = false;
        if (st.decision == "find" && st.hasLastValidBall) {
            const double lostSec = lastBallAgeMs / 1000.0;
            if (std::isfinite(lostSec) && lostSec >= 0.0 && lostSec <= 2.5) {
                in.hasLastKnownBall = true;
                in.lastKnownBallField = st.lastValidBallField;
                in.lastKnownBallBlend = 0.55 * (1.0 - lostSec / 2.5);
            }
        }
    }

    const BlockingPoseResult bp = computeBlockingPose(in);
    gk->mutableState().sightlinePeekActive = bp.sightlinePeekApplied;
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

    VelocityCommand cmd = computeBlockingVelocity(ctrl);
    cmd = applyGoalkeeperObstacleRepulsion(
        cmd,
        in.robotPose,
        in.blockingRobots,
        in.field,
        0.62,
        ctrl.vxLimit,
        ctrl.vxMinLimit,
        ctrl.vyLimit,
        ctrl.vthetaLimit);
    brain->client->setVelocity(cmd.vx, cmd.vy, cmd.vtheta, false, false, false);
    return NodeStatus::SUCCESS;
}

NodeStatus tickCameraTrackBall(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    const auto &cfg = gk->config();
    auto &st = gk->mutableState();
    const auto now = brain->monotonicNow();

    const bool localFresh = gk->isLocalBallFresh(now);
    const bool directBall = brain->data->ballDetected && localFresh;
    const bool localKnown = brain->tree->getEntry<bool>("ball_location_known") && localFresh;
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
        st.lastSeenBallNormY = ballY / std::max(1.0, brain->config->camPixY);
        st.lastSeenHeadPitch = brain->data->headPitch;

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
        // Proactive upward pitch lead ONLY when the ball is genuinely confirmed airborne
        // (never on distant flat ground balls near the upper edge of the image).
        const bool confirmedAerial = st.aerialBallDetected && st.estimatedBallZ > 0.34;
        const double aerialPitchLead = confirmedAerial ? -0.10 : 0.0;
        const double targetPitch = brain->data->headPitch + deltaPitch + aerialPitchLead;
        const double targetYaw = brain->data->headYaw - deltaYaw;
        sendRateLimitedHeadCommand(
            brain, targetPitch, targetYaw, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
        return NodeStatus::SUCCESS;
    }

    st.trackingCentered = false;

    // Mode 2: Local memory target (with short velocity extrapolation so camera leads
    // moving balls across brief robot occlusions instead of staring at a stale point).
    const double camZ = std::max(0.35, brain->config->robotHeight);
    if (localKnown) {
        const auto &b = brain->data->ball;
        const double localAgeMs = gk->localBallAgeMsec(now);
        double aimYaw = b.yawToRobot;
        double aimRange = b.range;
        Point aimRobot = b.posToRobot;
        const double velSpd = std::hypot(st.lastValidBallVel.x, st.lastValidBallVel.y);
        if (st.hasLastValidBall && velSpd >= 0.40 &&
            std::isfinite(localAgeMs) && localAgeMs >= 0.0 && localAgeMs <= 550.0) {
            const double dtLead = localAgeMs / 1000.0;
            const auto &fd = brain->config->fieldDimensions;
            const double px = std::clamp(
                b.posToField.x + st.lastValidBallVel.x * dtLead,
                -fd.length / 2.0,
                fd.length / 2.0);
            const double py = std::clamp(
                b.posToField.y + st.lastValidBallVel.y * dtLead,
                -fd.width / 2.0,
                fd.width / 2.0);
            const Pose2D pr = brain->data->field2robot({px, py, 0.0});
            if (std::isfinite(pr.x) && std::isfinite(pr.y)) {
                aimRobot = {pr.x, pr.y, 0.0};
                aimRange = std::hypot(pr.x, pr.y);
                aimYaw = std::atan2(pr.y, pr.x);
            }
        }
        if (!cfg.cameraFrontOnlyEnabled ||
            isObjectInFrontSector(aimRobot, aimYaw, cfg.cameraTrackingYawLimit)) {
            st.scanActive = false;
            st.cameraMode = "track_local_memory";
            const bool recentAerial =
                std::isfinite(st.estimatedBallZ) && st.estimatedBallZ > 0.34 &&
                std::isfinite(localAgeMs) && localAgeMs <= 450.0;
            const bool leftTopOfFrame =
                std::isfinite(st.lastSeenBallNormY) && st.lastSeenBallNormY < 0.38 &&
                std::isfinite(localAgeMs) && localAgeMs <= 450.0;
            const double estZ = recentAerial ? st.estimatedBallZ : 0.11;
            const double worldPitch = std::atan2(camZ - estZ, std::max(0.15, aimRange));
            double memPitch = worldPitch;
            if (recentAerial || leftTopOfFrame) {
                const double basePitch = std::isfinite(st.lastSeenHeadPitch)
                    ? std::min(st.lastSeenHeadPitch, worldPitch)
                    : worldPitch;
                memPitch = std::max(cfg.cameraPitchLimitUp, basePitch - 0.18);
            } else if (std::isfinite(localAgeMs) && localAgeMs <= 350.0 &&
                       std::isfinite(st.lastSeenHeadPitch)) {
                const double upwardBias = (aimRange > 2.0) ? -0.10 : 0.0;
                memPitch = std::max(
                    cfg.cameraPitchLimitUp,
                    std::min(st.lastSeenHeadPitch, worldPitch) + upwardBias);
            }
            sendRateLimitedHeadCommand(
                brain, memPitch, aimYaw, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
            return NodeStatus::SUCCESS;
        }
    }

    // Mode 3: Teammate ball hint (with short velocity extrapolation when teammate sees a moving ball)
    if (tmReliable && cfg.cameraUseTeammateBallHint) {
        const auto &tb = brain->data->tmBall;
        double aimYaw = tb.yawToRobot;
        double aimRange = tb.range;
        Point aimRobot = tb.posToRobot;
        const double tmVelSpd = std::hypot(st.tmBallVel.x, st.tmBallVel.y);
        if (tmVelSpd >= 0.40 && std::isfinite(st.tmBallAgeMsec)) {
            const double dtLead = std::clamp(st.tmBallAgeMsec / 1000.0, 0.0, 0.35);
            const auto &fd = brain->config->fieldDimensions;
            const double px = std::clamp(
                tb.posToField.x + st.tmBallVel.x * dtLead,
                -fd.length / 2.0,
                fd.length / 2.0);
            const double py = std::clamp(
                tb.posToField.y + st.tmBallVel.y * dtLead,
                -fd.width / 2.0,
                fd.width / 2.0);
            const Pose2D pr = brain->data->field2robot({px, py, 0.0});
            if (std::isfinite(pr.x) && std::isfinite(pr.y)) {
                aimRobot = {pr.x, pr.y, 0.0};
                aimRange = std::hypot(pr.x, pr.y);
                aimYaw = std::atan2(pr.y, pr.x);
            }
        }
        if (!cfg.cameraFrontOnlyEnabled ||
            isObjectInFrontSector(aimRobot, aimYaw, cfg.cameraTrackingYawLimit)) {
            st.scanActive = false;
            st.cameraMode = "track_team_hint";
            const double hintPitch = std::atan2(camZ - 0.11, std::max(0.25, aimRange));
            sendRateLimitedHeadCommand(
                brain, hintPitch, aimYaw, cfg.cameraMaxPitchRate, cfg.cameraMaxYawRate, true);
            return NodeStatus::SUCCESS;
        }
    }

    // Mode 4a: Focused reacquisition sweep around last-known / extrapolated sector
    // for the first 1.35 s after ball loss before falling back to full serpentine scan.
    if (st.hasLastValidBall) {
        const double lostSec = safeAgeMsec(now, st.lastValidBallTime) / 1000.0;
        if (std::isfinite(lostSec) && lostSec >= 0.0 && lostSec <= 1.35) {
            const auto &fd = brain->config->fieldDimensions;
            const double dtLead = std::min(lostSec, 0.65);
            const double px = std::clamp(
                st.lastValidBallField.x + st.lastValidBallVel.x * dtLead,
                -fd.length / 2.0,
                fd.length / 2.0);
            const double py = std::clamp(
                st.lastValidBallField.y + st.lastValidBallVel.y * dtLead,
                -fd.width / 2.0,
                fd.width / 2.0);
            const Pose2D pr = brain->data->field2robot({px, py, 0.0});
            if (std::isfinite(pr.x) && std::isfinite(pr.y) && pr.x > -0.25) {
                const double centerYaw = std::atan2(pr.y, std::max(0.15, pr.x));
                const auto desired = computeFocusedSearchHeadPose(
                    centerYaw,
                    lostSec,
                    cfg.cameraSearchPitchHigh,
                    cfg.cameraSearchPitchMiddle,
                    cfg.cameraSearchYawLimit,
                    0.48,
                    1.15);
                st.scanActive = false;
                st.cameraMode = "focused_reacquire";
                sendRateLimitedHeadCommand(
                    brain,
                    desired.pitch,
                    desired.yaw,
                    cfg.cameraSearchMaxPitchRate,
                    cfg.cameraSearchMaxYawRate,
                    false);
                return NodeStatus::SUCCESS;
            }
        }
    }

    // Mode 4b: Ball is behind or outside frontal sector -> serpentine recovery scan.
    runGoalkeeperSerpentineScan(brain);
    return NodeStatus::SUCCESS;
}

NodeStatus tickCameraFindBall(Brain *brain)
{
    auto *gk = brain->goalkeeper.get();
    if (brain->data->ballDetected && gk->isLocalBallFresh(brain->monotonicNow())) {
        return NodeStatus::SUCCESS;
    }
    // Delegate to tickCameraTrackBall so teammate ball hints (Mode 3) and
    // focused last-seen reacquisition (Mode 4a) run before full serpentine scan.
    return tickCameraTrackBall(brain);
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
    const auto now = brain->monotonicNow();

    const bool localFresh = gk->isLocalBallFresh(now);
    const bool directBall = brain->data->ballDetected && localFresh;
    const bool localKnown = brain->tree->getEntry<bool>("ball_location_known") && localFresh;
    const bool tmReliable = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    const double localAgeMs = gk->localBallAgeMsec(now);

    const bool recentDirectObs =
        directBall || localFresh || (st.heldThreat && st.occludedThreatHold);

    const double rawAgeMs = safeAgeMsec(now, st.rawBall.timePoint);
    const bool recentBehindBall =
        st.rawBall.behind &&
        std::isfinite(rawAgeMs) &&
        rawAgeMs >= -50.0 &&
        rawAgeMs <= cfg.perceptionBehindBallHoldMsec &&
        st.rawBall.range <= cfg.perceptionBehindBallRecoveryRange;

    const bool recentCloseBallLoss =
        !directBall &&
        !recentBehindBall &&
        std::isfinite(localAgeMs) &&
        localAgeMs >= -50.0 &&
        localAgeMs <= cfg.perceptionCloseBallHoldMsec &&
        std::isfinite(brain->data->ball.range) &&
        brain->data->ball.range <= cfg.perceptionCloseBallRange;

    const bool closeBall =
        directBall &&
        std::isfinite(brain->data->ball.range) &&
        brain->data->ball.range <= cfg.perceptionCloseBallRange;

    // Clearance direction radially away from own goal center, upgraded to an
    // outlet pass to an open striker teammate during GOAL_KICK or controlled clearances.
    const auto &fd = brain->config->fieldDimensions;
    const Point &refBall = localKnown ? brain->data->ball.posToField : brain->data->tmBall.posToField;
    const double ownGoalX = -fd.length / 2.0;
    double clearanceDir = std::atan2(refBall.y, std::max(0.15, refBall.x - ownGoalX));
    const bool controlledGoalieClearance =
        !st.postBlockClearance &&
        (!closeBall || brain->data->realGameSubState == "GOAL_KICK");
    if (controlledGoalieClearance) {
        std::vector<freekick_policy::SetPlayTeammate> teammates;
        const auto tmSnap = brain->data->snapshotTeamStatuses();
        const int numPlayers = std::clamp(brain->config->numOfPlayers, 1, HL_MAX_NUM_PLAYERS);
        for (int idx = 0; idx < numPlayers; ++idx) {
            const int pid = idx + 1;
            if (pid == brain->config->playerId) continue;
            if (brain->data->penalty[idx] != PENALTY_NONE) continue;
            const auto &tm = tmSnap[static_cast<std::size_t>(idx)];
            if (!tm.isAlive) continue;
            if (brain->monotonicElapsedMs(tm.timeLastCom) > 1500.0) continue;
            teammates.push_back({
                pid,
                {tm.robotPoseToField.x, tm.robotPoseToField.y},
                tm.isAlive,
                tm.role == "striker",
            });
        }
        std::vector<freekick_policy::Point> opponents;
        for (const auto &robot : brain->data->getRobots()) {
            if (robot.label == "Opponent" || robot.label == "Person") {
                opponents.push_back({robot.posToField.x, robot.posToField.y});
            }
        }
        const auto outlet = freekick_policy::chooseGoalKickPassTarget(
            {refBall.x, refBall.y},
            brain->config->playerId,
            teammates,
            opponents,
            {fd.length, fd.width});
        if (outlet.found && outlet.isPassToTeammate) {
            clearanceDir = std::atan2(outlet.target.y - refBall.y, outlet.target.x - refBall.x);
        }
    }
    brain->data->kickDir = clearanceDir;

    const double alignmentErr = toPInPI(clearanceDir - brain->data->robotBallAngleToField);
    const double bodyHeadingErr = toPInPI(clearanceDir - brain->data->robotPoseToField.theta);
    const bool alignedForKick =
        std::abs(alignmentErr) < cfg.kickAlignmentTolerance &&
        std::abs(bodyHeadingErr) < cfg.kickAlignmentTolerance;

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
    const bool ballAirborneNow =
        st.aerialBallDetected ||
        (std::isfinite(st.estimatedBallZ) && st.estimatedBallZ > 0.30);
    const bool mayClaim = goalkeeper::canGoalkeeperClaimBall(claimIn) && !ballAirborneNow;

    std::string prevDecision;
    getInput("decision_in", prevDecision);

    const bool approachingBallPending =
        cfg.predictionEnabled &&
        directBall &&
        !st.predictionActiveThreat &&
        !closeBall &&
        (
            // Freshly spotted ball outside close-control range: wait ~2-3 frames before rushing out.
            (st.recentObservations.size() < static_cast<std::size_t>(cfg.predictionMinSamples) &&
             brain->data->ball.range > cfg.perceptionCloseBallRange) ||
            // Ball already estimated moving toward own goal (let block_shot take over instead of chase).
            (st.lastPrediction.fitComputed &&
             st.lastPrediction.velocityX <= -std::abs(cfg.predictionMinTowardGoalSpeed))
        );

    goalkeeper::DecisionContext dctx{};
    dctx.incomingShot = cfg.predictionEnabled && st.predictionActiveThreat;
    dctx.recentDirectObservation = recentDirectObs;
    dctx.teamAssistedShot = cfg.predictionEnabled && st.teamAssistedThreat && !directBall;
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
    dctx.approachingBallPending = approachingBallPending;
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
    const auto now = brain->monotonicNow();

    const bool hasDirectThreat = cfg.predictionEnabled && st.predictionActiveThreat;
    const bool hasTeamThreat = cfg.predictionEnabled && !hasDirectThreat && st.teamAssistedThreat;
    if (!hasDirectThreat && !hasTeamThreat) {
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
        hasDirectThreat &&
        !st.currentThreat &&
        st.heldThreat &&
        cfg.predictionFreezeTargetDuringHold &&
        bt.hasCachedTarget &&
        bt.cachedDeadline.nanoseconds() > 0 &&
        now.get_clock_type() == bt.cachedDeadline.get_clock_type() &&
        now <= bt.cachedDeadline;

    if (hasTeamThreat) {
        // Occluded goalkeeper pre-positioning on teammate-reported shot: hold the
        // blocking line strictly inside the goal mouth without charging forward blindly.
        targetField = {st.blockLineX, std::clamp(st.teamPredInterceptY, -lateralLimit, lateralLimit)};
        targetTimeSec = std::max(0.0, st.teamPredTimeToBlock);
        forwardActive = false;
        frontIntercept = false;
        bt.targetSource = "team_assisted_prediction";
    } else if (useCachedHold) {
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
        // Never charge forward under a confirmed airborne ball (would let a parabolic lob
        // fly over the keeper's head); hold the blocking line laterally so the ball drops
        // into torso height.
        const bool airborneNow =
            st.aerialBallDetected ||
            (std::isfinite(st.estimatedBallZ) && st.estimatedBallZ > 0.34);
        const bool rayConverged =
            (!std::isfinite(st.interceptYStd) || st.interceptYStd <= 0.45) &&
            st.immManeuverProb <= 0.35;
        goalkeeper::ForwardInterceptInput fi{};
        fi.enabled = cfg.interceptEnabled && !airborneNow && rayConverged;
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

    const bool airborneNow =
        st.aerialBallDetected ||
        (std::isfinite(st.estimatedBallZ) && st.estimatedBallZ > 0.34);
    const bool isTallKeeper = (brain->config->robotHeight > 0.90);

    // K1 (shorter 0.80 m keeper defending forward at x=-6.15 m) airborne step-back:
    // High parabolic lobs (~1.35 m apex) can skim 3-5 cm over K1's head at x=-6.05 m.
    // Stepping back along the ball ray toward ownGoalX + 0.48 m (-6.52 m) brings the
    // descending ball squarely into chest height (~0.45-0.55 m).
    Point2D stanceTargetField = targetField;
    bool k1AirborneStepBack = false;
    if (!isTallKeeper && airborneNow && !forwardActive) {
        const double aerialBackX = -fd.length / 2.0 + 0.48;
        if (stanceTargetField.x > aerialBackX && st.lastPrediction.velocityX < -0.5) {
            const double dxBack = aerialBackX - targetField.x;
            const double dtBack = dxBack / st.lastPrediction.velocityX;
            stanceTargetField.x = aerialBackX;
            stanceTargetField.y = std::clamp(
                targetField.y + st.lastPrediction.velocityY * dtBack,
                -lateralLimit,
                lateralLimit);
            k1AirborneStepBack = true;
        }
    }

    // Anti-nutmeg planted-shin stance alignment for ground shots (>= 3.0 m/s):
    // Both T1 (~25 cm hip spacing) and K1 (~18 cm hip spacing) have a central gap between
    // left and right shins; centering the pelvis on a ground shot aligns the ankle gap with
    // the ball (5-hole nutmeg). Latching shinOffsetSign once per threat toward the robot's
    // starting side places the nearest planted shin dead-center on the ball ray, eliminates
    // mid-flight sign flips, and saves 9-12.5 cm of lateral travel. Aerial shots stay centered.
    const bool groundShotAlign =
        !airborneNow &&
        (!std::isfinite(st.estimatedBallZ) || st.estimatedBallZ <= 0.25) &&
        st.lastPrediction.speed >= 3.0 &&
        st.immManeuverProb < 0.85;
    const double rawLateralDemandM = std::abs(targetField.y - brain->data->robotPoseToField.y);
    const bool fastGroundRocket =
        groundShotAlign &&
        (st.lastPrediction.speed >= 7.5 ||
         (st.lastPrediction.speed >= 5.2 && rawLateralDemandM <= 0.38));
    if (groundShotAlign) {
        double activeSign = bt.shinOffsetSign;
        if (activeSign == 0.0) {
            const double robotToTargetY = brain->data->robotPoseToField.y - targetField.y;
            if (std::abs(robotToTargetY) >= 0.02) {
                activeSign = (robotToTargetY > 0.0) ? 1.0 : -1.0;
            } else {
                activeSign = (targetField.y >= 0.0) ? -1.0 : 1.0;
            }
            // Only permanently latch shinOffsetSign once the intercept ray has converged
            // (std <= 0.45 m) so a noisy first frame never locks the wrong side of the ball.
            if (!std::isfinite(st.interceptYStd) || st.interceptYStd <= 0.45) {
                bt.shinOffsetSign = activeSign;
            }
        }
        const double legHalfWidth = isTallKeeper ? 0.145 : 0.090;
        stanceTargetField.y = std::clamp(
            targetField.y + activeSign * legHalfWidth,
            -lateralLimit,
            lateralLimit);
    }

    const Pose2D targetRobot = brain->data->field2robot({stanceTargetField.x, stanceTargetField.y, 0.0});
    const double vxCap = forwardActive
        ? (frontIntercept ? cfg.interceptFrontVxLimit : cfg.interceptDiagonalVxLimit)
        : (k1AirborneStepBack ? std::max(cfg.blockVxLimit, 0.60) : cfg.blockVxLimit);

    const bool localKnownNow = brain->tree->getEntry<bool>("ball_location_known");
    const bool tmReliableNow = brain->tree->getEntry<bool>("tm_ball_pos_reliable");
    goalkeeper::BlockShotControlInput bci{};
    bci.targetInRobot = targetRobot;
    bci.ballYawInRobot = localKnownNow
        ? brain->data->ball.yawToRobot
        : (tmReliableNow ? brain->data->tmBall.yawToRobot : 0.0);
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
    bci.urgentVxLimit = k1AirborneStepBack ? 0.55 : cfg.blockUrgentVxLimit;
    bci.urgentVyLimit = cfg.blockUrgentVyLimit;
    bci.urgentVthetaLimit = cfg.blockUrgentVthetaLimit;
    bci.measuredVy = st.measuredOdomVel.vy;
    if (isTallKeeper) {
        if (fastGroundRocket) {
            // Precision shin alignment on T1 fast/near-center ground shots: moderate short
            // lateral steps (< 22 cm) to 46% (~0.575 m/s at vy=1.25) with 0.42 s stopping-distance
            // brake so the planted shin (14.5 cm offset) lands squarely on the ball ray without
            // coasting across into the 5-hole.
            bci.shortStepVyScale = 0.46;
            bci.lateralBrakingTimeSec = 0.42;
        } else {
            // T1 wide ground/bounce/aerial shots keep 100% continuous lateral thrust.
            bci.shortStepVyScale = 1.0;
            bci.lateralBrakingTimeSec = 0.0;
        }
    } else {
        bci.shortStepVyScale = k1AirborneStepBack ? 0.68 : 1.0;
        bci.lateralBrakingTimeSec = 0.25;
    }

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
