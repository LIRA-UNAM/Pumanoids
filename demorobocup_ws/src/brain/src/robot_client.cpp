#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <optional>
#ifdef BRAIN_ENABLE_BOOSTER_INTERNAL_SDK
#include <booster_internal/robot/b1/b1_loco_internal_api.hpp>
#endif
#include "brain.h"
#include "fallen_robot_avoidance_policy.h"
#include "robot_client.h"
#include "booster_interface/message_utils.hpp"
#include "utils/math.h"
#include "utils/print.h"
#include "utils/misc.h"

namespace {

// API IDs for RL skills.
// kVisualKick must match the public SDK: booster::robot::b1::LocoApiId::kVisualKick = 2038
constexpr int64_t kApiIdEnableVisualKickMode = 2038;   // kVisualKick (public SDK)
constexpr int64_t kApiIdRLKickBall           = 100011;  // kRLKickBall (internal SDK)
constexpr int64_t kApiIdRLFancyKickBall      = 100012;  // kRLFancyKickBall (internal SDK)
constexpr int kGetUpVersionV1 = 0;
constexpr int kGetUpVersionV2 = 1;

std::string BuildRLSkillKickParams(double kick_speed, double kick_dir, bool cancel)
{
    nlohmann::json body;
    body["kick_speed"] = static_cast<float>(kick_speed);
    body["kick_dir"] = static_cast<float>(kick_dir);
    body["cancel"] = cancel;
    return body.dump();
}

} // namespace

void RobotClient::init()
{
    publisher = brain->create_publisher<booster_msgs::msg::RpcReqMsg>("LocoApiTopicReq", 10);
}

int RobotClient::call(booster_interface::msg::BoosterApiReqMsg msg)
{
    std::string uuid = gen_uuid();
    auto message = booster_msgs::msg::RpcReqMsg();
    message.uuid = uuid;

    nlohmann::json req_header;
    req_header["api_id"] = msg.api_id;
    message.header = req_header.dump();
    message.body = msg.body;
    if (brain && brain->goalkeeper) {
        brain->goalkeeper->recordRpcRequest(uuid, msg.api_id);
    }
    publisher->publish(message);
    return 0;
}

int RobotClient::moveHead(double pitch, double yaw)
{
    // 软限位 (respects per-robot T1/K1 yaw and pitch bounds)
    yaw = cap(yaw, brain->config->headYawLimitLeft, brain->config->headYawLimitRight);
    if (brain->get_parameter("use_sim_time").as_bool() ||
        brain->config->useMujocoLocalization ||
        (brain->goalkeeper && brain->goalkeeper->isV2GoalkeeperActive())) {
        pitch = cap(pitch, brain->config->headPitchLimitDown, brain->config->headPitchLimitUp);
    } else {
        pitch = max(pitch, brain->config->headPitchLimitUp);
    }

#ifdef BRAIN_ENABLE_RERUN
    brain->log->setTimeNow();
    auto level = (fabs(pitch > 2.0) || fabs(yaw > 2.0)) ? rerun::TextLogLevel::Error : rerun::TextLogLevel::Info;
    brain->log->log("debug/move_head", rerun::TextLog(format("pitch: %.1f, yaw: %.1f", pitch, yaw)).with_level(level));
#endif

    return call(booster_interface::CreateRotateHeadMsg(pitch, yaw));
}

int RobotClient::standUp()
{
    booster_interface::msg::BoosterApiReqMsg msg;
    msg.api_id = static_cast<int64_t>(booster::robot::b1::LocoApiId::kGetUp);
    std::string versionLower;
    versionLower.reserve(brain->config->recoveryGetUpVersion.size());
    for (unsigned char c : brain->config->recoveryGetUpVersion) {
        versionLower.push_back(static_cast<char>(std::tolower(c)));
    }

    // SDK GetUpVersion uses kV1=0 and kV2=1 on the wire.
    const int getUpVersion =
        (versionLower == "kv2" || versionLower == "v2")
            ? kGetUpVersionV2
            : kGetUpVersionV1;
    nlohmann::json body;
    body["version"] = getUpVersion;
    msg.body = body.dump();

#ifdef BRAIN_ENABLE_RERUN
    brain->log->log(
        "RobotClient/standUp",
        rerun::TextLog(
            "Sending get-up request: version=" + brain->config->recoveryGetUpVersion +
            ", body=" + msg.body));
#endif
    return call(msg);
}

int RobotClient::kickBall(double kick_speed, double kick_dir, bool cancel)
{
    setVelocity(0.0, 0.0, 0.0, false, false, false); // 停止运动，准备踢球
    std::this_thread::sleep_for(std::chrono::milliseconds(10)); // 10ms后再发踢球命令,否则踢球命令可能下发不下去,原因待查

    std::string param = BuildRLSkillKickParams(kick_speed, kick_dir, cancel);

    booster_interface::msg::BoosterApiReqMsg msg;
    msg.api_id = kApiIdRLKickBall;
    msg.body = param;

    return call(msg);
}

int RobotClient::walkMode()
{
#ifdef BRAIN_ENABLE_BOOSTER_INTERNAL_SDK
    booster_interface::msg::BoosterApiReqMsg msg;
    msg.api_id = static_cast<int64_t>(booster_internal::robot::b1::LocoInternalApiId::kEnableRobocupWalkMode);
    nlohmann::json body;
    msg.body = body.dump();

    return call(msg);
#else
    RCLCPP_ERROR(brain->get_logger(), "RobotClient::walkMode requires private booster_internal SDK support (disabled in this build).");
    return -1;
#endif
}

int RobotClient::fancyKickBall(double kick_speed, double kick_dir, bool cancel)
{
    std::string param = BuildRLSkillKickParams(kick_speed, kick_dir, cancel);

    booster_interface::msg::BoosterApiReqMsg msg;
    msg.api_id = kApiIdRLFancyKickBall;
    msg.body = param;

    return call(msg);
}

int RobotClient::RLVisionKick(bool start)
{
    booster_interface::msg::BoosterApiReqMsg msg;
    // 目标机器人的运控协议已支持 2038，但本工程随带的较旧 SDK
    // 头文件还没有 kVisualKick / VisualKickVersion 枚举，因此使用协议值。
    msg.api_id = kApiIdEnableVisualKickMode;
    nlohmann::json body;
    body["start"] = start;
    std::string verLower;
    verLower.reserve(brain->config->RLVisionKickVisualKickVersion.size());
    for (unsigned char c : brain->config->RLVisionKickVisualKickVersion) {
        verLower.push_back(static_cast<char>(std::tolower(c)));
    }
    int visualKickVersion = 1; // SDK 协议: kV1=0, kV2=1
    if (verLower == "kv1" || verLower == "v1") {
        visualKickVersion = 0;
    } else if (verLower == "kv2" || verLower == "v2") {
        visualKickVersion = 1;
    }
    body["version"] = visualKickVersion;
    msg.body = body.dump();
    std::cout << "RobotClient::RLVisionKick called with start=" << (start ? "true" : "false") << std::endl;
    return call(msg);
}

int RobotClient::robocupWalk()
{
    std::cout << "RobotClient::robocupWalk exit VisualKick(false)" << std::endl;

    // Only exit VisualKick mode; gait/mode switch is handled elsewhere.
    return RLVisionKick(false);
}

int RobotClient::changeRobocupMode()
{
    std::cout << "RobotClient::changeRobocupMode switch to kSoccer and exit VisualKick(false)" << std::endl;

    int ret = call(booster_interface::CreateChangeModeMsg(booster::robot::RobotMode::kSoccer));
    if (ret != 0) return ret;

    return RLVisionKick(false);
}

int RobotClient::enterDamping()
{
    return call(booster_interface::CreateChangeModeMsg(booster::robot::RobotMode::kDamping));
}

int RobotClient::waveHand(bool doWaveHand)
{
    return call(booster_interface::CreateWaveHandMsg(booster::robot::b1::HandIndex::kRightHand, doWaveHand ? booster::robot::b1::HandAction::kHandOpen : booster::robot::b1::HandAction::kHandClose));
}

void RobotClient::requestFallenRobotAvoidance()
{
    const auto now = brain->monotonicNow();
    _fallenAvoidanceRequested = true;
    _fallenAvoidanceRequestUntil = now + rclcpp::Duration(2, 0);
}

int RobotClient::setVelocity(double x, double y, double theta, bool applyMinX, bool applyMinY, bool applyMinTheta)
{
#ifdef BRAIN_ENABLE_RERUN
    brain->log->setTimeNow();
    brain->log->log("RobotClient/setVelocity_in",
                    rerun::TextLog(format("vx: %.2f  vy: %.2f  vtheta: %.2f", x, y, theta)));
#endif

    const double reqX = x;
    const double reqY = y;
    const double reqTheta = theta;
    const auto now = brain->monotonicNow();
    const bool goalieBlockingShot =
        brain && brain->goalkeeper &&
        brain->goalkeeper->isV2GoalkeeperActive() &&
        brain->goalkeeper->state().decision == "block_shot";

    const double desiredSpeed = std::hypot(x, y);
    GameObject requestedFallenRobot;
    bool forcedAvoidance = false;
    if (_fallenAvoidanceRequested && !goalieBlockingShot) {
        const bool requestActive =
            _fallenAvoidanceRequestUntil.nanoseconds() > 0 &&
            _fallenAvoidanceRequestUntil.get_clock_type() == now.get_clock_type() &&
            now.nanoseconds() < _fallenAvoidanceRequestUntil.nanoseconds();
        forcedAvoidance = requestActive &&
            brain->hasFallenRobotInVisualKickZone(&requestedFallenRobot);
        if (!forcedAvoidance) {
            _fallenAvoidanceRequested = false;
        }
    }

    if (!brain->data->tmImInVisualKick && !goalieBlockingShot &&
        (forcedAvoidance || desiredSpeed > 1e-4)) {
        const double pathAngle = forcedAvoidance ? 0.0 : std::atan2(y, x);
        GameObject fallenRobot;
        double entryDistance = std::numeric_limits<double>::infinity();
        const bool fallenRobotOnPath = !forcedAvoidance &&
            brain->findFallenRobotOnPath(pathAngle, fallenRobot, &entryDistance);
        if (forcedAvoidance) {
            fallenRobot = requestedFallenRobot;
            const Point obstacleCenter = brain->robotObstacleCenterToRobot(fallenRobot);
            entryDistance = std::max(
                0.0,
                std::hypot(obstacleCenter.x, obstacleCenter.y) -
                    brain->robotObstacleRadius(fallenRobot) -
                    brain->selfRobotCollisionRadius());
        }

        if (forcedAvoidance || fallenRobotOnPath) {
            const Point obstacleCenter = brain->robotObstacleCenterToRobot(fallenRobot);
            const double obstacleAngle = std::atan2(obstacleCenter.y, obstacleCenter.x);
            const double obstacleSide = toPInPI(obstacleAngle - pathAngle);
            const double preferredSide = obstacleSide >= 0.0 ? -1.0 : 1.0;
            const double configuredAvoidanceSpeed = std::max(
                0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_speed").as_double());
            const double configuredMinimumVy = std::max(
                0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_vy").as_double());
            const double configuredReverseSpeed = std::max(
                0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_reverse_speed").as_double());
            double forwardSpeed = forcedAvoidance || entryDistance < 0.35
                ? 0.0
                : std::min(desiredSpeed, std::min(std::max(0.0, brain->config->vxLimit), configuredAvoidanceSpeed * 0.8));
            const double lateralSpeed = std::min(
                {std::max(0.0, brain->config->vyLimit),
                 configuredAvoidanceSpeed,
                 std::max(configuredMinimumVy, 0.20)});

            struct AvoidanceCandidate { double x = 0.0; double y = 0.0; double clearance = 0.0; };
            const auto makeCandidate = [&](double side, double candidateForwardSpeed) {
                AvoidanceCandidate candidate;
                const auto velocity = fallen_robot_avoidance_policy::makeAvoidanceVelocity(
                    pathAngle, candidateForwardSpeed, lateralSpeed, side,
                    std::max(0.0, brain->config->vxLimit),
                    std::max(0.0, brain->config->vyLimit));
                auto limitedVelocity = robot_path_planner_policy::limitVelocityMagnitude(
                    {velocity.x, velocity.y}, configuredAvoidanceSpeed);
                if (limitedVelocity.x < -1e-4) {
                    limitedVelocity = robot_path_planner_policy::limitVelocityMagnitude(
                        limitedVelocity, std::min(configuredAvoidanceSpeed, configuredReverseSpeed));
                }
                candidate.x = limitedVelocity.x;
                candidate.y = limitedVelocity.y;
                const double speed = std::hypot(candidate.x, candidate.y);
                const bool movingAwayFromPrimary =
                    candidate.x * obstacleCenter.x + candidate.y * obstacleCenter.y <= 1e-6;
                if (speed > 1e-4) {
                    const double candidateAngle = std::atan2(candidate.y, candidate.x);
                    candidate.clearance = entryDistance <= 0.01
                        ? brain->distToDepthObstacle(candidateAngle)
                        : brain->distToObstacle(candidateAngle, movingAwayFromPrimary ? &fallenRobot : nullptr);
                }
                return candidate;
            };

            const double minimumClearance = std::max(
                std::max(0.45, std::min(1.0, brain->config->safeDistance)),
                brain->config->collisionThreshold + 0.15);
            const bool sameTarget = _fallenAvoidanceTargetValid &&
                std::hypot(
                    fallenRobot.posToField.x - _fallenAvoidanceTargetX,
                    fallenRobot.posToField.y - _fallenAvoidanceTargetY) < 1.0;
            const bool sideLockActive = sameTarget &&
                std::fabs(_fallenAvoidanceSide) > 0.1 &&
                _fallenAvoidanceSideLockUntil.nanoseconds() > 0 &&
                _fallenAvoidanceSideLockUntil.get_clock_type() == now.get_clock_type() &&
                now.nanoseconds() < _fallenAvoidanceSideLockUntil.nanoseconds();

            auto positiveCandidate = makeCandidate(1.0, forwardSpeed);
            auto negativeCandidate = makeCandidate(-1.0, forwardSpeed);
            double avoidSide = fallen_robot_avoidance_policy::selectAvoidanceSide(
                preferredSide, _fallenAvoidanceSide, sideLockActive,
                positiveCandidate.clearance, negativeCandidate.clearance, minimumClearance);
            auto selectedCandidate = avoidSide > 0.0 ? positiveCandidate : negativeCandidate;

            if (selectedCandidate.clearance < minimumClearance && forwardSpeed > 1e-4) {
                forwardSpeed = 0.0;
                positiveCandidate = makeCandidate(1.0, forwardSpeed);
                negativeCandidate = makeCandidate(-1.0, forwardSpeed);
                avoidSide = fallen_robot_avoidance_policy::selectAvoidanceSide(
                    preferredSide, _fallenAvoidanceSide, sideLockActive,
                    positiveCandidate.clearance, negativeCandidate.clearance, minimumClearance);
                selectedCandidate = avoidSide > 0.0 ? positiveCandidate : negativeCandidate;
            }

            bool avoidanceDirectionSafe =
                lateralSpeed > 1e-4 && selectedCandidate.clearance >= minimumClearance;
            if (!avoidanceDirectionSafe) {
                const double localGoalDistance = std::max(1.0, std::min(2.0, brain->config->safeDistance + 0.5));
                const double planningClearance = std::max(
                    0.0, brain->get_parameter("obstacle_avoidance.robot_path_clearance").as_double());
                auto localPlan = brain->planRobotPath(
                    localGoalDistance * std::cos(pathAngle),
                    localGoalDistance * std::sin(pathAngle),
                    planningClearance, _fallenAvoidanceSide,
                    sameTarget && std::fabs(_fallenAvoidanceSide) > 0.1,
                    sideLockActive);
                if (sideLockActive && !localPlan.direct && !localPlan.hasPath) {
                    localPlan = brain->planRobotPath(
                        localGoalDistance * std::cos(pathAngle),
                        localGoalDistance * std::sin(pathAngle),
                        planningClearance, _fallenAvoidanceSide, true, false);
                }
                if (localPlan.hasPath) {
                    double escapeAngle = localPlan.direct
                        ? pathAngle
                        : std::atan2(localPlan.waypoint.y, localPlan.waypoint.x);
                    const double maximumEscapeSpeed = std::cos(escapeAngle) < 0.0
                        ? std::min(configuredAvoidanceSpeed, configuredReverseSpeed)
                        : configuredAvoidanceSpeed;
                    const double minimumEscapeVy = std::min(
                        {configuredMinimumVy, std::max(0.0, brain->config->vyLimit), maximumEscapeSpeed});
                    const double adjustedEscapeAngle =
                        robot_path_planner_policy::angleWithMinimumLateralSpeed(
                            escapeAngle, maximumEscapeSpeed, minimumEscapeVy,
                            std::fabs(localPlan.avoidanceSide) > 0.1 ? localPlan.avoidanceSide : avoidSide);
                    const auto clearanceAt = [&](double angle) {
                        return (localPlan.escapingOverlap || entryDistance <= 0.01)
                            ? brain->distToDepthObstacle(angle)
                            : brain->distToObstacle(angle);
                    };
                    double escapeClearance = clearanceAt(escapeAngle);
                    const double adjustedClearance = clearanceAt(adjustedEscapeAngle);
                    if (adjustedClearance >= 0.20) {
                        escapeAngle = adjustedEscapeAngle;
                        escapeClearance = adjustedClearance;
                    }
                    const double requiredClearance = (localPlan.escapingOverlap || entryDistance <= 0.01)
                        ? 0.20 : minimumClearance;
                    if (std::isfinite(escapeAngle) && escapeClearance >= requiredClearance) {
                        const double minimumSpeed = std::max(
                            0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_speed").as_double());
                        const double escapeSpeed = robot_path_planner_policy::velocityForPath(
                            escapeAngle, std::max(0.0, brain->config->vxLimit),
                            std::max(0.0, brain->config->vyLimit), localGoalDistance,
                            std::max(0.0, localPlan.minimumClearance), maximumEscapeSpeed,
                            minimumSpeed, minimumEscapeVy);
                        const auto escapeVelocity = robot_path_planner_policy::limitVelocityMagnitude(
                            {escapeSpeed * std::cos(escapeAngle), escapeSpeed * std::sin(escapeAngle)},
                            maximumEscapeSpeed);
                        selectedCandidate = {escapeVelocity.x, escapeVelocity.y, escapeClearance};
                        avoidanceDirectionSafe = std::hypot(selectedCandidate.x, selectedCandidate.y) > 1e-4;
                        if (std::fabs(selectedCandidate.y) > 0.05) {
                            avoidSide = std::copysign(1.0, selectedCandidate.y);
                        } else if (std::fabs(localPlan.avoidanceSide) > 0.1) {
                            avoidSide = localPlan.avoidanceSide;
                        }
                    }
                }
            }
            if (avoidanceDirectionSafe) {
                x = selectedCandidate.x;
                y = selectedCandidate.y;
                theta = 0.0;
                const bool sideFirstSelected = std::fabs(_fallenAvoidanceSide) <= 0.1;
                const bool sideChanged = _fallenAvoidanceSide * avoidSide < 0.0;
                if (sideFirstSelected || sideChanged) {
                    const double lockMsecs = std::max(
                        0.0, brain->get_parameter("obstacle_avoidance.avoidance_direction_lock_msecs").as_double());
                    _fallenAvoidanceSideLockUntil = now + rclcpp::Duration::from_seconds(lockMsecs / 1000.0);
                }
                _fallenAvoidanceSide = avoidSide;
                _fallenAvoidanceTargetX = fallenRobot.posToField.x;
                _fallenAvoidanceTargetY = fallenRobot.posToField.y;
                _fallenAvoidanceTargetValid = true;
            } else {
                x = 0.0;
                y = 0.0;
                const double recoveryRate = std::min(
                    std::max(0.0, brain->config->vthetaLimit),
                    std::max(0.0, brain->get_parameter("obstacle_avoidance.blocked_recovery_turn_rate").as_double()));
                theta = avoidSide * recoveryRate;
            }
        }
    }

    // Smooth acceleration ramp for field-player humanoid stability (bypassed for
    // explicit zero-stop commands and goalkeeper dive blocks so reactivity is preserved).
    const bool isExplicitStop = (std::fabs(x) < 1e-4 && std::fabs(y) < 1e-4 && std::fabs(theta) < 1e-4);
    if (!isExplicitStop && !goalieBlockingShot &&
        brain->get_parameter("obstacle_avoidance.enable_velocity_ramp").as_bool() &&
        _lastCmdTime.nanoseconds() > 0 &&
        _lastCmdTime.get_clock_type() == now.get_clock_type()) {
        const double dtSec = (now - _lastCmdTime).seconds();
        if (dtSec > 0.002 && dtSec <= 0.35) {
            const double maxAx = std::max(0.2, brain->get_parameter("obstacle_avoidance.max_accel_x").as_double());
            const double maxAy = std::max(0.2, brain->get_parameter("obstacle_avoidance.max_accel_y").as_double());
            const double maxAth = std::max(0.5, brain->get_parameter("obstacle_avoidance.max_accel_theta").as_double());
            const auto ramped = robot_path_planner_policy::rampVelocity2D(
                {_vx, _vy}, {x, y}, maxAx, maxAy, dtSec);
            x = ramped.x;
            y = ramped.y;
            const double maxDth = maxAth * dtSec;
            theta = _vtheta + std::clamp(theta - _vtheta, -maxDth, maxDth);
        }
    }

    // 速度指令太小时, 给一个最小速度, 以防止不响应 TODO 转为参数化
    double minx = 0.3, miny = 0.3, mintheta = 0.3;
    if (applyMinX && fabs(x) < minx && fabs(x) > 1e-5)
        x = x > 0 ? minx : -minx;
    if (applyMinY && fabs(y) < miny && fabs(y) > 1e-5)
        y = y > 0 ? miny : -miny;
    if (applyMinTheta && fabs(theta) < mintheta && fabs(theta) > 1e-5)
        theta = theta > 0 ? mintheta : -mintheta;
    double vxLower = -brain->config->vxLimit;
    if (brain->get_parameter("use_sim_time").as_bool() ||
        brain->config->useMujocoLocalization ||
        (brain->goalkeeper && brain->goalkeeper->isV2GoalkeeperActive())) {
        vxLower = std::max(vxLower, brain->config->vxMin);
    }
    x = cap(x, brain->config->vxLimit, vxLower);
    y = cap(y, brain->config->vyLimit, -brain->config->vyLimit);
    theta = cap(theta, brain->config->vthetaLimit, -brain->config->vthetaLimit);


    // brain->log->log("RobotClient/velocity_out/x", rerun::Scalar(x));
    // brain->log->log("RobotClient/velocity_out/y", rerun::Scalar(y));
    // brain->log->log("RobotClient/velocity_out/theta", rerun::Scalar(theta));
    
#ifdef BRAIN_ENABLE_RERUN
    // log simulated path based on velocity
    vector<Pose2D> path = {{0, 0, 0}}; // 坐标系是以机器人的位置为 0,0, linear 速度方向为 theta = 0 的坐标系
    double v = norm(x, y);
    double simStep = 1e-1; double simLength = 5.;
    for (int i = 0; i < simLength/simStep; i++) {
        double dt = simStep * (i + 1);
        if (fabs(theta) < 1e-3) path.push_back({v * dt, 0, 0});
        else path.push_back({v/theta * sin(theta * dt), v/theta * (1 - cos(theta * dt)), theta * dt});
    }
    vector<Pose2D> path_f = {};
    for (int i = 0; i < path.size(); i++) {
        auto p = trans(
            path[i].x, path[i].y, path[i].theta, 
            brain->data->robotPoseToField.x, 
            brain->data->robotPoseToField.y, 
            brain->data->robotPoseToField.theta + atan2(y, x), 
            "back"
        );
        path_f.push_back({p[0], -p[1], -p[2]});
    }
    
    vector<rerun::components::Vector2D> vectors = {};
    vector<rerun::components::Position2D> origins = {};
    vector<rerun::components::Color> colors;
    for (int i = 1; i < path_f.size(); i++) {
        auto p0 = path_f[i-1];
        auto p1 = path_f[i];
        origins.push_back({p0.x, p0.y});
        vectors.push_back({p1.x - p0.x, p1.y - p0.y});
        colors.push_back({0, 0, 255 * (1 - i / path_f.size() / 2.0)});
    }

    // brain->log->log(
    //     "field/projected_path",
    //     rerun::Arrows2D::from_vectors(vectors)
    //         .with_origins(origins)
    //         .with_colors(colors)
    //         .with_radii(0.005)
    //         .with_draw_order(40)
    // );
    if (path_f.size() > 0) {
        auto p = path_f[0];
        brain->log->log(
            "field/velocity",
            rerun::Arrows2D::from_vectors({{v * cos(p.theta), v * sin(p.theta)}})
                .with_origins({{p.x, p.y}})
                .with_colors(0xCCCCCCFF)
                .with_radii(0.005)
                .with_draw_order(40)
        );
    }
#endif
    // prtWarn(format("path_f size: %d", path_f.size()));
    _vx = x; _vy = y; _vtheta = theta; // remember last command. 可以近似作为当前机器人的速度使用. 
    _lastCmdTime = brain->monotonicNow();
    if (fabs(_vx) > 1e-3 || fabs(_vy) > 1e-3 || fabs(_vtheta) > 1e-3) _lastNonZeroCmdTime = brain->monotonicNow();
    if (brain && brain->goalkeeper) {
        brain->goalkeeper->recordVelocityCommand({reqX, reqY, reqTheta}, {x, y, theta});
    }
#ifdef BRAIN_ENABLE_RERUN
    brain->log->log("RobotClient/setVelocity_out",
        rerun::TextLog(format("vx: %.2f  vy: %.2f  vtheta: %.2f", x, y, theta)));
#endif
    return call(booster_interface::CreateMoveMsg(x, y, theta));
}

int RobotClient::crabWalk(double angle, double speed) {
    double vxFactor = brain->config->vxFactor;   // 用于调整 vx, vx *= vxFactor, 以补偿 x, y 方向的速度参数与实际速度比例的偏差, 使运动方向准确
    double yawOffset = brain->config->yawOffset; // 用于补偿定位角度的偏差
    double vxLimit = brain->config->vxLimit;
    double vyLimit = brain->config->vyLimit;

    // 计算速度指令
    double cmdAngle = angle + yawOffset;
    double vx = cos(cmdAngle) * speed * vxFactor;
    double vy = sin(cmdAngle) * speed;

    if (fabs(vy) > vyLimit) {
        vx *= vyLimit / fabs(vy);
        vy = vyLimit * fabs(vy) / vy;
    }

    return setVelocity(vx, vy, 0);
}



bool RobotClient::isStandingStill(double timeBuffer) {
    return fabs(_vx) < 1e-3 && fabs(_vy) < 1e-3 && fabs(_vtheta) < 1e-3 && brain->msecsSince(_lastNonZeroCmdTime) > timeBuffer;
}

int RobotClient::moveToPoseOnField(double tx, double ty, double ttheta, double longRangeThreshold, double turnThreshold, double vxLimit, double vyLimit, double vthetaLimit, double xTolerance, double yTolerance, double thetaTolerance, bool avoidObstacle) {
    Pose2D target_f, target_r; // 移动目标在 field 和 robot 坐标系中的 Pose
    static Pose2D target_temp_r; // 用于避障的 temp_target
    static rclcpp::Time timeEndTempTarget = brain->monotonicNow(); // 在此时间之前, 执行 temp_target, 而不是真正的 target

    if (brain->monotonicNow() < timeEndTempTarget) { // 执行用于避障的暂时目标
        target_r = target_temp_r;
        vxLimit = 0.4;
        vyLimit = 0.4;
    } else { // 避障时间已过, 执行真正的目标
        target_f.x = tx;
        target_f.y = ty;
        target_f.theta = ttheta;
        target_r = brain->data->field2robot(target_f);
    }

    double targetAngle = atan2(target_r.y, target_r.x);
    double targetDist = norm(target_r.x, target_r.y);

    double vx, vy, vtheta;

    // 已经到达目标?
    if (
        (fabs(brain->data->robotPoseToField.x - target_f.x) < xTolerance) && (fabs(brain->data->robotPoseToField.y - target_f.y) < yTolerance) && (fabs(toPInPI(brain->data->robotPoseToField.theta - target_f.theta)) < thetaTolerance))
    {
        return setVelocity(0, 0, 0);
    }

    // 较远时
    static double breakOscillate = 0.0;
    if (targetDist > longRangeThreshold - breakOscillate)
    {
        breakOscillate = 0.5;

        // 角度较大, 先转向目标点
        if (fabs(targetAngle) > turnThreshold)
        {
            vtheta = cap(targetAngle, vthetaLimit, -vthetaLimit);
        } else {
            vx = cap(target_r.x, vxLimit, -vxLimit);
            vtheta = cap(targetAngle, vthetaLimit, -vthetaLimit);

        }
    } else { // 比较近了
        breakOscillate = 0.0;
        vx = cap(target_r.x, vxLimit, -vxLimit);
        vy = cap(target_r.y, vyLimit, -vyLimit);
        vtheta = cap(target_r.theta, vthetaLimit, -vthetaLimit);
    }

    // 避障
    if (avoidObstacle) {
        double etc = msecsToCollide(vx, vy, vtheta); // estimated time to collide
        double eta = norm(target_r.x, target_r.y) / max(1e-5, norm(vx, vy)) * 1000;// estimated time to arrive

        auto color = 0x00FF00FF;
        if (etc < 3000) color = 0xFF0000FF;
        else if (etc < 5000) color = 0x00FF00FF;
        else color = 0x00FF00FF;

#ifdef BRAIN_ENABLE_RERUN
        brain->log->setTimeNow();
        brain->log->log(
            "tick/time_to_collide",
            rerun::LineStrips2D(rerun::LineStrip2D({{10., -200.}, {10. + min(etc / 10, 1260.), -200.}}))
                .with_colors(color)
                .with_radii(2.0)
                .with_draw_order(10)
                .with_labels({format("etc:  %.0fms", etc)})
        );
#endif
        if (etc < min(eta, 3000.)) {
            std::srand(std::time(0));
            vx = (std::rand() / (RAND_MAX / 0.02)) - 0.01; // step on spot, don't full stop
            vy = 0.0;
            vtheta = 0;

            auto rbtPose = brain->data->robotPoseToField;
            double theta0 = toPInPI(atan2(ty - rbtPose.y, tx - rbtPose.x) - rbtPose.theta);
            double theta1;
            double vx_temp, vy_temp;
            for (int i = 0; i < 9; i++) {
                theta1 = theta0 + M_PI / 9 * i;
                vx_temp = 0.4 * cos(theta1);
                vy_temp = 0.4 * sin(theta1);
                if (msecsToCollide(vx_temp, vy_temp, 0) > 3000) break;

                theta1 = theta0 - M_PI / 9 * i;
                vx_temp = 0.4 * cos(theta1);
                vy_temp = 0.4 * sin(theta1);
                if (msecsToCollide(vx_temp, vy_temp, 0) > 3000) break;
            }
#ifdef BRAIN_ENABLE_RERUN
            brain->log->log("debug/avoidObstacle", rerun::TextLog(format(
                "theta1 = %.2f",
                theta1
            )));
#endif
            target_temp_r.x = 1 * cos(theta1);
            target_temp_r.y = 1 * sin(theta1);
            timeEndTempTarget = brain->monotonicNow() + rclcpp::Duration(3.5, 0.0);
        }
        else if (etc < min(eta, 6000.)) {
            vtheta += 0.2;
        }
    }

    return setVelocity(vx, vy, vtheta);
}

int RobotClient::moveToPoseOnField2(double tx, double ty, double ttheta, double longRangeThreshold, double turnThreshold, double vxLimit, double vyLimit, double vthetaLimit, double xTolerance, double yTolerance, double thetaTolerance, bool avoidObstacle) {
    const double safeDist = std::max(0.2, brain->config->safeDistance);
    const auto now = brain->monotonicNow();
    const double range = norm(tx - brain->data->robotPoseToField.x, ty - brain->data->robotPoseToField.y);
    if (range > longRangeThreshold * (_move2LongRange ? 0.9 : 1.0)) {
        _move2LongRange = true;
    } else {
        _move2LongRange = false;
    }

    double vx = 0.0, vy = 0.0, vtheta = 0.0;
    const double tarDir = atan2(ty - brain->data->robotPoseToField.y, tx - brain->data->robotPoseToField.x);
    const double faceDir = brain->data->robotPoseToField.theta;
    const double tarDir_r = toPInPI(tarDir - faceDir);
    const double configuredMinimumVy = std::max(
        0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_vy").as_double());
    const double avoidanceVyLimit = std::min(
        std::max(0.0, brain->config->vyLimit),
        std::max(std::max(0.0, vyLimit), configuredMinimumVy));

    ObstacleAvoidanceLogRecord avoidanceLog;
    avoidanceLog.source = "move2";
    avoidanceLog.reason = "direct";
    avoidanceLog.targetX = tx;
    avoidanceLog.targetY = ty;
    avoidanceLog.targetRange = range;
    avoidanceLog.targetAngle = tarDir_r;
    avoidanceLog.safeDistance = safeDist;

    const auto blockedRecoveryTurn = [&](double selectedAngle) {
        const double configuredRate = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.blocked_recovery_turn_rate").as_double());
        const double rate = std::min(configuredRate, std::max(0.0, vthetaLimit));
        if (!std::isfinite(rate) || rate <= 1e-4) return 0.0;
        const double delta = toPInPI(selectedAngle - tarDir_r);
        return (std::fabs(delta) > 0.1 ? std::copysign(rate, delta) : rate);
    };

    bool avoidanceCommand = false;
    const auto applyAvoidance = [&]() {
        if (!avoidObstacle) {
            _move2AvoidActive = false;
            _move2AvoidSide = 0.0;
            return false;
        }
        const double planningClearance = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.robot_path_clearance").as_double());
        const double lockMsecs = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.avoidance_direction_lock_msecs").as_double());
        const bool preferPreviousSide = _move2AvoidActive && std::fabs(_move2AvoidSide) > 0.1;
        const bool hardLockActive = preferPreviousSide &&
            _move2AvoidUntil.nanoseconds() > 0 &&
            _move2AvoidUntil.get_clock_type() == now.get_clock_type() &&
            now.nanoseconds() < _move2AvoidUntil.nanoseconds();
        auto plan = brain->planRobotPath(
            range * std::cos(tarDir_r), range * std::sin(tarDir_r),
            planningClearance, _move2AvoidSide, preferPreviousSide, hardLockActive);
        if (hardLockActive && !plan.direct && !plan.hasPath) {
            plan = brain->planRobotPath(
                range * std::cos(tarDir_r), range * std::sin(tarDir_r),
                planningClearance, _move2AvoidSide, true, false);
        }
        const double targetClearance = brain->distToObstacle(tarDir_r);
        avoidanceLog.planDirect = plan.direct;
        avoidanceLog.planHasPath = plan.hasPath;
        avoidanceLog.escapingOverlap = plan.escapingOverlap;
        avoidanceLog.overlappingObstacleCount = plan.overlappingObstacleCount;
        avoidanceLog.waypointX = plan.waypoint.x;
        avoidanceLog.waypointY = plan.waypoint.y;
        avoidanceLog.pathMinimumClearance = plan.minimumClearance;
        avoidanceLog.pathStartClearance = plan.startClearance;
        avoidanceLog.escapeClearanceGain = plan.escapeClearanceGain;
        avoidanceLog.avoidanceSide = plan.avoidanceSide;
        avoidanceLog.pathClearance = planningClearance;
        avoidanceLog.targetClearance = targetClearance;
        avoidanceLog.selectedAngle = tarDir_r;
        avoidanceLog.selectedClearance = targetClearance;

        const bool routeBlocked = !plan.direct ||
            targetClearance < std::min(safeDist, range + 0.15);
        if (!routeBlocked) {
            _move2AvoidActive = false;
            _move2AvoidSide = 0.0;
            return false;
        }
        _move2AvoidActive = true;
        avoidanceCommand = true;

        double avoidAngle = (!plan.direct && plan.hasPath)
            ? std::atan2(plan.waypoint.y, plan.waypoint.x)
            : brain->calcAvoidDir(tarDir_r, safeDist);
        const bool visualPathSafe = plan.direct || plan.escapingOverlap ||
            (plan.hasPath && plan.minimumClearance >= -0.01);
        double selectedClearance = plan.escapingOverlap
            ? brain->distToDepthObstacle(avoidAngle)
            : brain->distToObstacle(avoidAngle);
        bool usedScanFallback = false;
        if (!visualPathSafe || selectedClearance < 0.20) {
            avoidAngle = brain->calcAvoidDir(tarDir_r, safeDist);
            selectedClearance = brain->distToObstacle(avoidAngle);
            usedScanFallback = true;
        }
        if (!std::isfinite(avoidAngle) || selectedClearance < 0.20) {
            vx = 0.0;
            vy = 0.0;
            vtheta = blockedRecoveryTurn(avoidAngle);
            avoidanceLog.reason = std::fabs(vtheta) > 1e-4 ? "blocked_turn" : "blocked_stop";
            avoidanceLog.selectedAngle = avoidAngle;
            avoidanceLog.selectedClearance = selectedClearance;
            return true;
        }

        const double preferredSpeed = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_speed").as_double());
        const double reverseSpeed = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_reverse_speed").as_double());
        const double maximumSpeed = std::cos(avoidAngle) < 0.0
            ? std::min(preferredSpeed, reverseSpeed)
            : preferredSpeed;
        const double minimumVy = std::min({configuredMinimumVy, avoidanceVyLimit, maximumSpeed});
        const double adjustedAngle = robot_path_planner_policy::angleWithMinimumLateralSpeed(
            avoidAngle, maximumSpeed, minimumVy,
            std::fabs(plan.avoidanceSide) > 0.1 ? plan.avoidanceSide : _move2AvoidSide);
        if (std::fabs(toPInPI(adjustedAngle - avoidAngle)) > 1e-4) {
            const double adjustedClearance = plan.escapingOverlap
                ? brain->distToDepthObstacle(adjustedAngle)
                : brain->distToObstacle(adjustedAngle);
            if (adjustedClearance >= 0.20) {
                avoidAngle = adjustedAngle;
                selectedClearance = adjustedClearance;
            }
        }
        const double minimumSpeed = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_speed").as_double());
        const double clearance = plan.direct
            ? std::max(0.25, std::min(safeDist, 0.60))
            : std::max(0.0, plan.minimumClearance);
        const double avoidSpeed = robot_path_planner_policy::velocityForPath(
            avoidAngle, std::max(0.0, vxLimit), avoidanceVyLimit, range,
            clearance, maximumSpeed, minimumSpeed, minimumVy);
        const auto limitedVelocity = robot_path_planner_policy::limitVelocityMagnitude(
            {avoidSpeed * std::cos(avoidAngle), avoidSpeed * std::sin(avoidAngle)},
            maximumSpeed);
        vx = limitedVelocity.x;
        vy = limitedVelocity.y;
        vtheta = 0.0;
        avoidanceLog.reason = plan.escapingOverlap
            ? "escape_overlap"
            : ((usedScanFallback || !plan.hasPath) ? "scan_fallback" : "detour");
        avoidanceLog.selectedAngle = avoidAngle;
        avoidanceLog.selectedClearance = selectedClearance;
        if (!plan.escapingOverlap) {
            const double selectedSide = std::fabs(std::sin(avoidAngle)) > 0.05
                ? std::copysign(1.0, std::sin(avoidAngle))
                : plan.avoidanceSide;
            if (std::fabs(selectedSide) > 0.1) {
                const bool sideFirstSelected = std::fabs(_move2AvoidSide) <= 0.1;
                const bool sideChanged = _move2AvoidSide * selectedSide < 0.0;
                if (sideFirstSelected || sideChanged) {
                    _move2AvoidUntil = now + rclcpp::Duration::from_seconds(lockMsecs / 1000.0);
                }
                _move2AvoidSide = selectedSide;
                avoidanceLog.avoidanceSide = selectedSide;
            }
        }
        if (std::hypot(vx, vy) < 1e-4) {
            vtheta = blockedRecoveryTurn(avoidAngle);
            avoidanceLog.reason = std::fabs(vtheta) > 1e-4 ? "blocked_turn" : "blocked_stop";
        }
        _move2Backing = std::cos(avoidAngle) < 0.0;
        return true;
    };

    if (!applyAvoidance()) {
        if (_move2LongRange) {
            if (fabs(tarDir_r) > turnThreshold) {
                vx = 0.0;
                vy = 0.0;
                vtheta = tarDir_r;
            } else {
                vx = cap(range, vxLimit, -vxLimit);
                vy = 0.0;
                vtheta = tarDir_r;
            }
        } else {
            vx = range * cos(tarDir_r);
            vy = range * sin(tarDir_r);
            vtheta = toPInPI(ttheta - faceDir);
            if (fabs(vx) < xTolerance && fabs(vy) < yTolerance && fabs(vtheta) < thetaTolerance) {
                vx = 0.0;
                vy = 0.0;
                vtheta = 0.0;
            }
        }
    }

    vx = cap(vx, vxLimit, -vxLimit);
    vy = cap(vy, avoidanceCommand ? avoidanceVyLimit : vyLimit, -(avoidanceCommand ? avoidanceVyLimit : vyLimit));
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);
    avoidanceLog.sentVx = vx;
    avoidanceLog.sentVy = vy;
    avoidanceLog.sentVtheta = vtheta;
    if (avoidObstacle) brain->logObstacleAvoidance(std::move(avoidanceLog));
    return setVelocity(
        vx, vy, vtheta,
        !avoidanceCommand, !avoidanceCommand, !avoidanceCommand);
}

int RobotClient::moveToPoseOnField3(double tx, double ty, double ttheta, double longRangeThreshold, double turnThreshold, double vxLimit, double vyLimit, double vthetaLimit, double xTolerance, double yTolerance, double thetaTolerance, bool avoidObstacle) {
    const bool isFreekickStartPlacing = brain->isFreekickStartPlacing();
    const double safeDist = std::max(
        0.2,
        isFreekickStartPlacing
            ? brain->get_parameter("obstacle_avoidance.freekick_start_placing_safe_distance").as_double()
            : brain->config->safeDistance);
    const auto now = brain->monotonicNow();
    const double range = norm(tx - brain->data->robotPoseToField.x, ty - brain->data->robotPoseToField.y);
    if (range > longRangeThreshold * (_move3LongRange ? 0.9 : 1.0)) {
        _move3LongRange = true;
    } else {
        _move3LongRange = false;
    }

    double vx = 0.0, vy = 0.0, vtheta = 0.0;
    const double tarDir = atan2(ty - brain->data->robotPoseToField.y, tx - brain->data->robotPoseToField.x);
    const double faceDir = brain->data->robotPoseToField.theta;
    const double tarDir_r = toPInPI(tarDir - faceDir);
    const double configuredMinimumVy = std::max(
        0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_vy").as_double());
    const double avoidanceVyLimit = std::min(
        std::max(0.0, brain->config->vyLimit),
        std::max(std::max(0.0, vyLimit), configuredMinimumVy));

    bool avoidanceCommand = false;
    if (avoidObstacle) {
        const double planningClearance = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.robot_path_clearance").as_double());
        const double lockMsecs = std::max(
            0.0, brain->get_parameter("obstacle_avoidance.avoidance_direction_lock_msecs").as_double());
        const bool preferPreviousSide = _move3AvoidActive && std::fabs(_move3AvoidSide) > 0.1;
        const bool hardLockActive = preferPreviousSide &&
            _move3AvoidUntil.nanoseconds() > 0 &&
            _move3AvoidUntil.get_clock_type() == now.get_clock_type() &&
            now.nanoseconds() < _move3AvoidUntil.nanoseconds();
        auto plan = brain->planRobotPath(
            range * std::cos(tarDir_r), range * std::sin(tarDir_r),
            planningClearance, _move3AvoidSide, preferPreviousSide, hardLockActive);
        if (hardLockActive && !plan.direct && !plan.hasPath) {
            plan = brain->planRobotPath(
                range * std::cos(tarDir_r), range * std::sin(tarDir_r),
                planningClearance, _move3AvoidSide, true, false);
        }
        const double targetClearance = brain->distToObstacle(tarDir_r);
        if (!plan.direct || targetClearance < std::min(safeDist, range + 0.15)) {
            _move3AvoidActive = true;
            avoidanceCommand = true;
            double avoidAngle = (!plan.direct && plan.hasPath)
                ? std::atan2(plan.waypoint.y, plan.waypoint.x)
                : brain->calcAvoidDir(tarDir_r, safeDist);
            const bool visualPathSafe = plan.direct || plan.escapingOverlap ||
                (plan.hasPath && plan.minimumClearance >= -0.01);
            double selectedClearance = plan.escapingOverlap
                ? brain->distToDepthObstacle(avoidAngle)
                : brain->distToObstacle(avoidAngle);
            if (!visualPathSafe || selectedClearance < 0.20) {
                avoidAngle = brain->calcAvoidDir(tarDir_r, safeDist);
                selectedClearance = brain->distToObstacle(avoidAngle);
            }
            if (!std::isfinite(avoidAngle) || selectedClearance < 0.20) {
                vx = 0.0;
                vy = 0.0;
                const double rate = std::min(
                    std::max(0.0, brain->get_parameter("obstacle_avoidance.blocked_recovery_turn_rate").as_double()),
                    std::max(0.0, vthetaLimit));
                vtheta = rate;
            } else {
                const double preferredSpeed = std::max(
                    0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_speed").as_double());
                const double reverseSpeed = std::max(
                    0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_reverse_speed").as_double());
                const double maximumSpeed = std::cos(avoidAngle) < 0.0
                    ? std::min(preferredSpeed, reverseSpeed)
                    : preferredSpeed;
                const double minimumVy = std::min({configuredMinimumVy, avoidanceVyLimit, maximumSpeed});
                const double minimumSpeed = std::max(
                    0.0, brain->get_parameter("obstacle_avoidance.robot_avoidance_min_speed").as_double());
                const double clearance = plan.direct
                    ? std::max(0.25, std::min(safeDist, 0.60))
                    : std::max(0.0, plan.minimumClearance);
                const double avoidSpeed = robot_path_planner_policy::velocityForPath(
                    avoidAngle, std::max(0.0, vxLimit), avoidanceVyLimit, range,
                    clearance, maximumSpeed, minimumSpeed, minimumVy);
                const auto limitedVelocity = robot_path_planner_policy::limitVelocityMagnitude(
                    {avoidSpeed * std::cos(avoidAngle), avoidSpeed * std::sin(avoidAngle)},
                    maximumSpeed);
                vx = limitedVelocity.x;
                vy = limitedVelocity.y;
                vtheta = 0.0;
                if (!plan.escapingOverlap) {
                    const double selectedSide = std::fabs(std::sin(avoidAngle)) > 0.05
                        ? std::copysign(1.0, std::sin(avoidAngle))
                        : plan.avoidanceSide;
                    if (std::fabs(selectedSide) > 0.1) {
                        if (std::fabs(_move3AvoidSide) <= 0.1 || _move3AvoidSide * selectedSide < 0.0) {
                            _move3AvoidUntil = now + rclcpp::Duration::from_seconds(lockMsecs / 1000.0);
                        }
                        _move3AvoidSide = selectedSide;
                    }
                }
            }
        } else {
            _move3AvoidActive = false;
            _move3AvoidSide = 0.0;
        }
    } else {
        _move3AvoidActive = false;
        _move3AvoidSide = 0.0;
    }

    if (!avoidanceCommand) {
        if (_move3LongRange) {
            if (fabs(tarDir_r) > turnThreshold) {
                vx = 0.0;
                vy = 0.0;
                vtheta = tarDir_r;
            } else {
                vx = cap(range, vxLimit, -vxLimit);
                vy = 0.0;
                vtheta = tarDir_r;
            }
        } else {
            vx = range * cos(tarDir_r);
            vy = range * sin(tarDir_r);
            vtheta = toPInPI(ttheta - faceDir);
            if (fabs(vx) < xTolerance && fabs(vy) < yTolerance && fabs(vtheta) < thetaTolerance) {
                vx = 0.0;
                vy = 0.0;
                vtheta = 0.0;
            }
        }
    }

    vx = cap(vx, vxLimit, -vxLimit);
    vy = cap(vy, avoidanceCommand ? avoidanceVyLimit : vyLimit, -(avoidanceCommand ? avoidanceVyLimit : vyLimit));
    vtheta = cap(vtheta, vthetaLimit, -vthetaLimit);
    return setVelocity(
        vx, vy, vtheta,
        !avoidanceCommand, !avoidanceCommand, !avoidanceCommand);
}

double RobotClient::msecsToCollide(double vx, double vy, double vtheta, double maxTime) {
    auto robots = brain->data->getRobots();

    if (robots.size() == 0) return maxTime; // 无障碍时, 直接返回最大时间.
    if (vx < 1e-3 && vy < 1e-3) return maxTime; // 速度非常小时, 认为不会碰撞, 同时避免后面除零的问题.

    brain->log->setTimeNow();

    // 先简化计算, 不考虑 vtheta
    double x0 = brain->data->robotPoseToField.x;
    double y0 = brain->data->robotPoseToField.y;
    double robotTheta = brain->data->robotPoseToField.theta;

    Line path = {
        x0, y0,
        x0 + vx * cos(robotTheta) * maxTime / 1000, y0 + vy * sin(robotTheta) * maxTime / 1000
    };

    double minDist = 1e6;
    const double SAFE_DIST = 0.6;
    for (int i = 0; i < robots.size(); i++) {
        auto pose = robots[i].posToField;
        Point2D p = {pose.x, pose.y};
        double distToPath = pointMinDistToLine(p, path);
#ifdef BRAIN_ENABLE_RERUN
        brain->log->log("debug/msecsToCollide", rerun::TextLog(format(
            "i = %d, rbt at (%.2f, %.2f), obstacle at (%.2f, %.2f), distToPath = %.2f",
            i, x0, y0, p.x, p.y, distToPath
        )));
#endif
        if (distToPath < SAFE_DIST) {
            Line line = {x0, y0, pose.x, pose.y};
            double angle = angleBetweenLines(line, path);
            double l = norm(pose.x - x0, pose.y - y0);
            double d = l*cos(angle) - sqrt(SAFE_DIST*SAFE_DIST - l*l*sin(angle)*sin(angle));
#ifdef BRAIN_ENABLE_RERUN
            brain->log->log("debug/msecsToCollide", rerun::TextLog(format(
                "angle: %.2f, l: %.2f, d: %.2f",
                angle, l, d
            )));
#endif
            if (d < minDist) minDist = d;
        }
    }

    return min(maxTime, minDist / norm(vx, vy) * 1000);
}
