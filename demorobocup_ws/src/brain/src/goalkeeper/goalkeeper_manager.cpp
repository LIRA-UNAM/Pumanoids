#include "goalkeeper/goalkeeper_manager.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

#include <booster/robot/b1/b1_loco_api.hpp>

#include "brain.h"
#include "utils/math.h"

namespace goalkeeper {

namespace {

constexpr int64_t kApiIdGetUp = 2008;
constexpr int64_t kApiIdShoot = 2024;
constexpr int64_t kApiIdGetUpWithMode = 2025;
constexpr int64_t kApiIdVisualKick = 2038;
constexpr int64_t kApiIdRLKickBall = 100011;
constexpr int64_t kApiIdRLFancyKickBall = 100012;
constexpr int kRpcStatusServerRefused = 501;

double safeMsecDiff(const rclcpp::Time &now, const rclcpp::Time &then)
{
    if (then.nanoseconds() <= 0 || now.get_clock_type() != then.get_clock_type()) {
        return std::numeric_limits<double>::infinity();
    }
    return (now - then).nanoseconds() / 1e6;
}

double jsonSafeDouble(double value, double fallback = -1.0)
{
    return std::isfinite(value) ? value : fallback;
}

} // namespace

GoalkeeperManager::GoalkeeperManager(Brain *brain) : brain_(brain) {}

void GoalkeeperManager::declareParameters()
{
    auto *n = brain_;
    // Robot physical bounds (extended for T1/K1 profiles)
    n->declare_parameter<double>("robot.vx_min", -0.5);
    n->declare_parameter<double>("robot.head_yaw_limit_left", 1.1);
    n->declare_parameter<double>("robot.head_yaw_limit_right", -1.1);
    n->declare_parameter<double>("robot.head_pitch_limit_up", 0.0);
    n->declare_parameter<double>("robot.head_pitch_limit_down", 1.1);
    n->declare_parameter<double>("strategy.tm_ball_confidence_threshold", 65.0);

    // Goalkeeper selector & mode
    n->declare_parameter<std::string>("goalkeeper.engine", cfg_.engine);
    n->declare_parameter<std::string>("goalkeeper.mode", cfg_.mode);

    // Ready
    n->declare_parameter<double>("goalkeeper.ready.dist_to_goalline", cfg_.readyDistToGoalline);
    n->declare_parameter<double>("goalkeeper.ready.dist_tolerance", cfg_.readyDistTolerance);
    n->declare_parameter<double>("goalkeeper.ready.theta_tolerance", cfg_.readyThetaTolerance);
    n->declare_parameter<double>("goalkeeper.ready.long_range_threshold", cfg_.readyLongRangeThreshold);
    n->declare_parameter<double>("goalkeeper.ready.turn_threshold", cfg_.readyTurnThreshold);
    n->declare_parameter<double>("goalkeeper.ready.vx_limit", cfg_.readyVxLimit);
    n->declare_parameter<double>("goalkeeper.ready.vy_limit", cfg_.readyVyLimit);
    n->declare_parameter<double>("goalkeeper.ready.vtheta_limit", cfg_.readyVthetaLimit);
    n->declare_parameter<bool>("goalkeeper.ready.avoid_obstacles", cfg_.readyAvoidObstacles);

    // Blocking (bisector)
    n->declare_parameter<double>("goalkeeper.blocking.dist_to_goalline", cfg_.blockingDistToGoalline);
    n->declare_parameter<double>("goalkeeper.blocking.dist_tolerance", cfg_.blockingDistTolerance);
    n->declare_parameter<double>("goalkeeper.blocking.theta_tolerance", cfg_.blockingThetaTolerance);
    n->declare_parameter<double>("goalkeeper.blocking.vx_limit", cfg_.blockingVxLimit);
    n->declare_parameter<double>("goalkeeper.blocking.vy_limit", cfg_.blockingVyLimit);
    n->declare_parameter<double>("goalkeeper.blocking.vtheta_limit", cfg_.blockingVthetaLimit);
    n->declare_parameter<double>("goalkeeper.blocking.position_gain", cfg_.blockingPositionGain);
    n->declare_parameter<double>("goalkeeper.blocking.orientation_gain", cfg_.blockingOrientationGain);
    n->declare_parameter<bool>("goalkeeper.blocking.limit_to_goal_mouth", cfg_.blockingLimitToGoalMouth);
    n->declare_parameter<double>("goalkeeper.blocking.lateral_margin", cfg_.blockingLateralMargin);

    // Chase
    n->declare_parameter<double>("goalkeeper.chase.threshold", cfg_.chaseThreshold);
    n->declare_parameter<double>("goalkeeper.chase.vx_limit", cfg_.chaseVxLimit);
    n->declare_parameter<double>("goalkeeper.chase.vy_limit", cfg_.chaseVyLimit);
    n->declare_parameter<double>("goalkeeper.chase.vtheta_limit", cfg_.chaseVthetaLimit);
    n->declare_parameter<double>("goalkeeper.chase.target_distance", cfg_.chaseTargetDistance);
    n->declare_parameter<double>("goalkeeper.chase.safe_distance", cfg_.chaseSafeDistance);
    n->declare_parameter<bool>("goalkeeper.chase.defensive_clamp_enabled", cfg_.chaseDefensiveClampEnabled);
    n->declare_parameter<double>("goalkeeper.chase.max_depth_from_goalline", cfg_.chaseMaxDepthFromGoalline);

    // Adjust
    n->declare_parameter<double>("goalkeeper.adjust.turn_threshold", cfg_.adjustTurnThreshold);
    n->declare_parameter<double>("goalkeeper.adjust.range", cfg_.adjustRange);
    n->declare_parameter<double>("goalkeeper.adjust.vx_limit", cfg_.adjustVxLimit);
    n->declare_parameter<double>("goalkeeper.adjust.vy_limit", cfg_.adjustVyLimit);
    n->declare_parameter<double>("goalkeeper.adjust.vtheta_limit", cfg_.adjustVthetaLimit);

    // Claim
    n->declare_parameter<double>("goalkeeper.claim.max_ball_range", cfg_.claimMaxBallRange);
    n->declare_parameter<double>("goalkeeper.claim.max_cost", cfg_.claimMaxCost);
    n->declare_parameter<double>("goalkeeper.claim.extra_depth", cfg_.claimExtraDepth);
    n->declare_parameter<double>("goalkeeper.claim.lateral_margin", cfg_.claimLateralMargin);
    n->declare_parameter<bool>("goalkeeper.claim.require_team_lead", cfg_.claimRequireTeamLead);

    // Camera
    n->declare_parameter<double>("goalkeeper.camera.track_tolerance_ratio", cfg_.cameraTrackToleranceRatio);
    n->declare_parameter<double>("goalkeeper.camera.center_tolerance_factor", cfg_.cameraCenterToleranceFactor);
    n->declare_parameter<double>("goalkeeper.camera.filter_time_constant_sec", cfg_.cameraFilterTimeConstantSec);
    n->declare_parameter<double>("goalkeeper.camera.command_interval_sec", cfg_.cameraCommandIntervalSec);
    n->declare_parameter<double>("goalkeeper.camera.max_pitch_rate", cfg_.cameraMaxPitchRate);
    n->declare_parameter<double>("goalkeeper.camera.max_yaw_rate", cfg_.cameraMaxYawRate);
    n->declare_parameter<double>("goalkeeper.camera.min_command_change", cfg_.cameraMinCommandChange);
    n->declare_parameter<double>("goalkeeper.camera.search_cycle_msec", cfg_.cameraSearchCycleMsec);
    n->declare_parameter<double>("goalkeeper.camera.search_max_pitch_rate", cfg_.cameraSearchMaxPitchRate);
    n->declare_parameter<double>("goalkeeper.camera.search_max_yaw_rate", cfg_.cameraSearchMaxYawRate);
    n->declare_parameter<bool>("goalkeeper.camera.front_only_enabled", cfg_.cameraFrontOnlyEnabled);
    n->declare_parameter<double>("goalkeeper.camera.search_yaw_limit", cfg_.cameraSearchYawLimit);
    n->declare_parameter<double>("goalkeeper.camera.tracking_yaw_limit", cfg_.cameraTrackingYawLimit);
    n->declare_parameter<bool>("goalkeeper.camera.use_teammate_ball_hint", cfg_.cameraUseTeammateBallHint);
    n->declare_parameter<double>("goalkeeper.camera.pitch_limit_up", cfg_.cameraPitchLimitUp);
    n->declare_parameter<double>("goalkeeper.camera.search_pitch_high", cfg_.cameraSearchPitchHigh);
    n->declare_parameter<double>("goalkeeper.camera.search_pitch_middle", cfg_.cameraSearchPitchMiddle);
    n->declare_parameter<double>("goalkeeper.camera.search_pitch_low", cfg_.cameraSearchPitchLow);

    // Kick
    n->declare_parameter<std::string>("goalkeeper.kick.type", cfg_.kickType);
    n->declare_parameter<double>("goalkeeper.kick.alignment_tolerance", cfg_.kickAlignmentTolerance);
    n->declare_parameter<double>("goalkeeper.kick.default.speed_limit", cfg_.kickDefaultSpeedLimit);
    n->declare_parameter<double>("goalkeeper.kick.default.min_msec", cfg_.kickDefaultMinMsec);
    n->declare_parameter<bool>("goalkeeper.kick.default.enable_stabilize", cfg_.kickDefaultEnableStabilize);
    n->declare_parameter<double>("goalkeeper.kick.default.stabilize_msec", cfg_.kickDefaultStabilizeMsec);
    n->declare_parameter<double>("goalkeeper.kick.default.exit_range", cfg_.kickDefaultExitRange);
    n->declare_parameter<bool>("goalkeeper.kick.default.abort_when_ball_moved", cfg_.kickDefaultAbortWhenBallMoved);
    n->declare_parameter<double>("goalkeeper.kick.default.ball_move_threshold", cfg_.kickDefaultBallMoveThreshold);
    n->declare_parameter<double>("goalkeeper.kick.visual.min_msec", cfg_.kickVisualMinMsec);
    n->declare_parameter<double>("goalkeeper.kick.visual.max_msec", cfg_.kickVisualMaxMsec);
    n->declare_parameter<double>("goalkeeper.kick.visual.range", cfg_.kickVisualRange);
    n->declare_parameter<double>("goalkeeper.kick.visual.pre_delay_msec", cfg_.kickVisualPreDelayMsec);
    n->declare_parameter<double>("goalkeeper.kick.visual.post_delay_msec", cfg_.kickVisualPostDelayMsec);

    // Team ball
    n->declare_parameter<bool>("goalkeeper.team_ball.use_location_known", cfg_.teamBallUseLocationKnown);
    n->declare_parameter<double>("goalkeeper.team_ball.max_observation_age_msec", cfg_.teamBallMaxObservationAgeMsec);

    // Perception
    n->declare_parameter<bool>("goalkeeper.perception.front_ball_filter_enabled", cfg_.perceptionFrontBallFilterEnabled);
    n->declare_parameter<bool>("goalkeeper.perception.reject_behind_own_goal", cfg_.perceptionRejectBehindOwnGoal);
    n->declare_parameter<double>("goalkeeper.perception.local_ball_max_age_msec", cfg_.perceptionLocalBallMaxAgeMsec);
    n->declare_parameter<double>("goalkeeper.perception.close_ball_range", cfg_.perceptionCloseBallRange);
    n->declare_parameter<double>("goalkeeper.perception.close_ball_hold_msec", cfg_.perceptionCloseBallHoldMsec);
    n->declare_parameter<double>("goalkeeper.perception.behind_ball_recovery_range", cfg_.perceptionBehindBallRecoveryRange);
    n->declare_parameter<double>("goalkeeper.perception.behind_ball_hold_msec", cfg_.perceptionBehindBallHoldMsec);
    n->declare_parameter<int>("goalkeeper.perception.behind_ball_min_consecutive", cfg_.perceptionBehindBallMinConsecutive);
    n->declare_parameter<bool>("goalkeeper.perception.monocular_aerial_correction_enabled", cfg_.perceptionMonocularAerialCorrectionEnabled);
    n->declare_parameter<double>("goalkeeper.perception.ball_diameter_m", cfg_.perceptionBallDiameterM);
    n->declare_parameter<double>("goalkeeper.perception.camera_fx", cfg_.perceptionCameraFx);
    n->declare_parameter<double>("goalkeeper.perception.camera_fy", cfg_.perceptionCameraFy);

    // Prediction
    n->declare_parameter<bool>("goalkeeper.prediction.enabled", cfg_.predictionEnabled);
    n->declare_parameter<std::string>("goalkeeper.prediction.filter_type", cfg_.predictionFilterType);
    n->declare_parameter<bool>("goalkeeper.prediction.require_localization", cfg_.predictionRequireLocalization);
    n->declare_parameter<double>("goalkeeper.prediction.history_msec", cfg_.predictionHistoryMsec);
    n->declare_parameter<int>("goalkeeper.prediction.max_samples", cfg_.predictionMaxSamples);
    n->declare_parameter<int>("goalkeeper.prediction.min_samples", cfg_.predictionMinSamples);
    n->declare_parameter<double>("goalkeeper.prediction.min_span_msec", cfg_.predictionMinSpanMsec);
    n->declare_parameter<double>("goalkeeper.prediction.min_speed", cfg_.predictionMinSpeed);
    n->declare_parameter<double>("goalkeeper.prediction.max_speed", cfg_.predictionMaxSpeed);
    n->declare_parameter<double>("goalkeeper.prediction.min_toward_goal_speed", cfg_.predictionMinTowardGoalSpeed);
    n->declare_parameter<double>("goalkeeper.prediction.min_r_squared", cfg_.predictionMinRSquared);
    n->declare_parameter<double>("goalkeeper.prediction.max_residual", cfg_.predictionMaxResidual);
    n->declare_parameter<double>("goalkeeper.prediction.max_sample_jump", cfg_.predictionMaxSampleJump);
    n->declare_parameter<bool>("goalkeeper.prediction.dynamic_jump_filter_enabled", cfg_.predictionDynamicJumpFilterEnabled);
    n->declare_parameter<double>("goalkeeper.prediction.max_sample_jump_margin", cfg_.predictionMaxSampleJumpMargin);
    n->declare_parameter<bool>("goalkeeper.prediction.continuity_filter_enabled", cfg_.predictionContinuityFilterEnabled);
    n->declare_parameter<double>("goalkeeper.prediction.field_margin", cfg_.predictionFieldMargin);
    n->declare_parameter<bool>("goalkeeper.prediction.reject_outside_field", cfg_.predictionRejectOutsideField);
    n->declare_parameter<double>("goalkeeper.prediction.min_ball_confidence", cfg_.predictionMinBallConfidence);
    n->declare_parameter<double>("goalkeeper.prediction.recency_weight", cfg_.predictionRecencyWeight);
    n->declare_parameter<double>("goalkeeper.prediction.deceleration", cfg_.predictionDeceleration);
    n->declare_parameter<double>("goalkeeper.prediction.imm_roll_accel_noise", cfg_.predictionImmRollAccelNoise);
    n->declare_parameter<double>("goalkeeper.prediction.imm_maneuver_accel_noise", cfg_.predictionImmManeuverAccelNoise);
    n->declare_parameter<double>("goalkeeper.prediction.imm_meas_noise_base", cfg_.predictionImmMeasNoiseBase);
    n->declare_parameter<double>("goalkeeper.prediction.imm_meas_noise_per_meter", cfg_.predictionImmMeasNoisePerMeter);
    n->declare_parameter<double>("goalkeeper.prediction.imm_max_intercept_std", cfg_.predictionImmMaxInterceptStd);
    n->declare_parameter<double>("goalkeeper.prediction.step_interval_msec", cfg_.predictionStepIntervalMsec);
    n->declare_parameter<int>("goalkeeper.prediction.step_count", cfg_.predictionStepCount);
    n->declare_parameter<double>("goalkeeper.prediction.goal_margin", cfg_.predictionGoalMargin);
    n->declare_parameter<double>("goalkeeper.prediction.min_time_to_block", cfg_.predictionMinTimeToBlock);
    n->declare_parameter<double>("goalkeeper.prediction.max_time_to_block", cfg_.predictionMaxTimeToBlock);
    n->declare_parameter<double>("goalkeeper.prediction.activation_hold_msec", cfg_.predictionActivationHoldMsec);
    n->declare_parameter<bool>("goalkeeper.prediction.freeze_target_during_hold", cfg_.predictionFreezeTargetDuringHold);
    n->declare_parameter<double>("goalkeeper.prediction.post_block_claim_msec", cfg_.predictionPostBlockClaimMsec);

    // Intercept
    n->declare_parameter<bool>("goalkeeper.prediction.intercept.enabled", cfg_.interceptEnabled);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.max_forward_distance", cfg_.interceptMaxForwardDistance);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.front_max_forward_distance", cfg_.interceptFrontMaxForwardDistance);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.front_min_forward_distance", cfg_.interceptFrontMinForwardDistance);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.front_lateral_threshold", cfg_.interceptFrontLateralThreshold);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.min_ball_separation", cfg_.interceptMinBallSeparation);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.search_step", cfg_.interceptSearchStep);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.robot_speed_min", cfg_.interceptRobotSpeedMin);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.robot_speed_max", cfg_.interceptRobotSpeedMax);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.measured_speed_gain", cfg_.interceptMeasuredSpeedGain);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.safety_time_sec", cfg_.interceptSafetyTimeSec);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.diagonal_vx_limit", cfg_.interceptDiagonalVxLimit);
    n->declare_parameter<double>("goalkeeper.prediction.intercept.front_vx_limit", cfg_.interceptFrontVxLimit);

    // Block control
    n->declare_parameter<double>("goalkeeper.prediction.block.vx_limit", cfg_.blockVxLimit);
    n->declare_parameter<double>("goalkeeper.prediction.block.vy_limit", cfg_.blockVyLimit);
    n->declare_parameter<double>("goalkeeper.prediction.block.vtheta_limit", cfg_.blockVthetaLimit);
    n->declare_parameter<double>("goalkeeper.prediction.block.position_gain", cfg_.blockPositionGain);
    n->declare_parameter<double>("goalkeeper.prediction.block.reaction_margin_sec", cfg_.blockReactionMarginSec);
    n->declare_parameter<double>("goalkeeper.prediction.block.target_tolerance", cfg_.blockTargetTolerance);
    n->declare_parameter<bool>("goalkeeper.prediction.block.apply_min_velocity", cfg_.blockApplyMinVelocity);
    n->declare_parameter<double>("goalkeeper.prediction.block.urgent_time_sec", cfg_.blockUrgentTimeSec);
    n->declare_parameter<double>("goalkeeper.prediction.block.urgent_lateral_error", cfg_.blockUrgentLateralError);
    n->declare_parameter<double>("goalkeeper.prediction.block.urgent_vx_limit", cfg_.blockUrgentVxLimit);
    n->declare_parameter<double>("goalkeeper.prediction.block.urgent_vy_limit", cfg_.blockUrgentVyLimit);
    n->declare_parameter<double>("goalkeeper.prediction.block.urgent_vtheta_limit", cfg_.blockUrgentVthetaLimit);

    // Telemetry
    n->declare_parameter<bool>("goalkeeper.telemetry.enabled", cfg_.telemetryEnabled);
    n->declare_parameter<double>("goalkeeper.telemetry.rate_hz", cfg_.telemetryRateHz);
}

void GoalkeeperManager::init()
{
    refreshConfig();
    const auto statusQos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    pubDecision_ = brain_->create_publisher<std_msgs::msg::String>("/brain/goalkeeper/decision", statusQos);
    pubStatus_ = brain_->create_publisher<std_msgs::msg::String>("/brain/goalkeeper/status", statusQos);
    subRpcResp_ = brain_->create_subscription<booster_msgs::msg::RpcRespMsg>(
        "LocoApiTopicResp", 20,
        [this](const booster_msgs::msg::RpcRespMsg &msg) { handleLocoApiResponse(msg); });
}

void GoalkeeperManager::refreshConfig()
{
    auto *n = brain_;
    n->get_parameter("robot.vx_limit", cfg_.robotVxMax);
    n->get_parameter("robot.vx_min", cfg_.robotVxMin);
    n->get_parameter("robot.vy_limit", cfg_.robotVyLimit);
    n->get_parameter("robot.vtheta_limit", cfg_.robotVthetaLimit);
    n->get_parameter("robot.head_yaw_limit_left", cfg_.headYawLimitLeft);
    n->get_parameter("robot.head_yaw_limit_right", cfg_.headYawLimitRight);
    n->get_parameter("robot.head_pitch_limit_up", cfg_.headPitchLimitUp);
    n->get_parameter("robot.head_pitch_limit_down", cfg_.headPitchLimitDown);
    n->get_parameter("strategy.tm_ball_confidence_threshold", cfg_.teamBallConfidenceThreshold);
    n->get_parameter("strategy.tm_ball_dist_threshold", cfg_.teamBallDistThreshold);

    n->get_parameter("goalkeeper.engine", cfg_.engine);
    n->get_parameter("goalkeeper.mode", cfg_.mode);

    n->get_parameter("goalkeeper.ready.dist_to_goalline", cfg_.readyDistToGoalline);
    n->get_parameter("goalkeeper.ready.dist_tolerance", cfg_.readyDistTolerance);
    n->get_parameter("goalkeeper.ready.theta_tolerance", cfg_.readyThetaTolerance);
    n->get_parameter("goalkeeper.ready.long_range_threshold", cfg_.readyLongRangeThreshold);
    n->get_parameter("goalkeeper.ready.turn_threshold", cfg_.readyTurnThreshold);
    n->get_parameter("goalkeeper.ready.vx_limit", cfg_.readyVxLimit);
    n->get_parameter("goalkeeper.ready.vy_limit", cfg_.readyVyLimit);
    n->get_parameter("goalkeeper.ready.vtheta_limit", cfg_.readyVthetaLimit);
    n->get_parameter("goalkeeper.ready.avoid_obstacles", cfg_.readyAvoidObstacles);

    n->get_parameter("goalkeeper.blocking.dist_to_goalline", cfg_.blockingDistToGoalline);
    n->get_parameter("goalkeeper.blocking.dist_tolerance", cfg_.blockingDistTolerance);
    n->get_parameter("goalkeeper.blocking.theta_tolerance", cfg_.blockingThetaTolerance);
    n->get_parameter("goalkeeper.blocking.vx_limit", cfg_.blockingVxLimit);
    n->get_parameter("goalkeeper.blocking.vy_limit", cfg_.blockingVyLimit);
    n->get_parameter("goalkeeper.blocking.vtheta_limit", cfg_.blockingVthetaLimit);
    n->get_parameter("goalkeeper.blocking.position_gain", cfg_.blockingPositionGain);
    n->get_parameter("goalkeeper.blocking.orientation_gain", cfg_.blockingOrientationGain);
    n->get_parameter("goalkeeper.blocking.limit_to_goal_mouth", cfg_.blockingLimitToGoalMouth);
    n->get_parameter("goalkeeper.blocking.lateral_margin", cfg_.blockingLateralMargin);

    n->get_parameter("goalkeeper.chase.threshold", cfg_.chaseThreshold);
    n->get_parameter("goalkeeper.chase.vx_limit", cfg_.chaseVxLimit);
    n->get_parameter("goalkeeper.chase.vy_limit", cfg_.chaseVyLimit);
    n->get_parameter("goalkeeper.chase.vtheta_limit", cfg_.chaseVthetaLimit);
    n->get_parameter("goalkeeper.chase.target_distance", cfg_.chaseTargetDistance);
    n->get_parameter("goalkeeper.chase.safe_distance", cfg_.chaseSafeDistance);
    n->get_parameter("goalkeeper.chase.defensive_clamp_enabled", cfg_.chaseDefensiveClampEnabled);
    n->get_parameter("goalkeeper.chase.max_depth_from_goalline", cfg_.chaseMaxDepthFromGoalline);

    n->get_parameter("goalkeeper.adjust.turn_threshold", cfg_.adjustTurnThreshold);
    n->get_parameter("goalkeeper.adjust.range", cfg_.adjustRange);
    n->get_parameter("goalkeeper.adjust.vx_limit", cfg_.adjustVxLimit);
    n->get_parameter("goalkeeper.adjust.vy_limit", cfg_.adjustVyLimit);
    n->get_parameter("goalkeeper.adjust.vtheta_limit", cfg_.adjustVthetaLimit);

    n->get_parameter("goalkeeper.claim.max_ball_range", cfg_.claimMaxBallRange);
    n->get_parameter("goalkeeper.claim.max_cost", cfg_.claimMaxCost);
    n->get_parameter("goalkeeper.claim.extra_depth", cfg_.claimExtraDepth);
    n->get_parameter("goalkeeper.claim.lateral_margin", cfg_.claimLateralMargin);
    n->get_parameter("goalkeeper.claim.require_team_lead", cfg_.claimRequireTeamLead);

    n->get_parameter("goalkeeper.camera.track_tolerance_ratio", cfg_.cameraTrackToleranceRatio);
    n->get_parameter("goalkeeper.camera.center_tolerance_factor", cfg_.cameraCenterToleranceFactor);
    n->get_parameter("goalkeeper.camera.filter_time_constant_sec", cfg_.cameraFilterTimeConstantSec);
    n->get_parameter("goalkeeper.camera.command_interval_sec", cfg_.cameraCommandIntervalSec);
    n->get_parameter("goalkeeper.camera.max_pitch_rate", cfg_.cameraMaxPitchRate);
    n->get_parameter("goalkeeper.camera.max_yaw_rate", cfg_.cameraMaxYawRate);
    n->get_parameter("goalkeeper.camera.min_command_change", cfg_.cameraMinCommandChange);
    n->get_parameter("goalkeeper.camera.search_cycle_msec", cfg_.cameraSearchCycleMsec);
    n->get_parameter("goalkeeper.camera.search_max_pitch_rate", cfg_.cameraSearchMaxPitchRate);
    n->get_parameter("goalkeeper.camera.search_max_yaw_rate", cfg_.cameraSearchMaxYawRate);
    n->get_parameter("goalkeeper.camera.front_only_enabled", cfg_.cameraFrontOnlyEnabled);
    n->get_parameter("goalkeeper.camera.search_yaw_limit", cfg_.cameraSearchYawLimit);
    n->get_parameter("goalkeeper.camera.tracking_yaw_limit", cfg_.cameraTrackingYawLimit);
    n->get_parameter("goalkeeper.camera.use_teammate_ball_hint", cfg_.cameraUseTeammateBallHint);
    n->get_parameter("goalkeeper.camera.pitch_limit_up", cfg_.cameraPitchLimitUp);
    n->get_parameter("goalkeeper.camera.search_pitch_high", cfg_.cameraSearchPitchHigh);
    n->get_parameter("goalkeeper.camera.search_pitch_middle", cfg_.cameraSearchPitchMiddle);
    n->get_parameter("goalkeeper.camera.search_pitch_low", cfg_.cameraSearchPitchLow);

    n->get_parameter("goalkeeper.kick.type", cfg_.kickType);
    n->get_parameter("goalkeeper.kick.alignment_tolerance", cfg_.kickAlignmentTolerance);
    n->get_parameter("goalkeeper.kick.default.speed_limit", cfg_.kickDefaultSpeedLimit);
    n->get_parameter("goalkeeper.kick.default.min_msec", cfg_.kickDefaultMinMsec);
    n->get_parameter("goalkeeper.kick.default.enable_stabilize", cfg_.kickDefaultEnableStabilize);
    n->get_parameter("goalkeeper.kick.default.stabilize_msec", cfg_.kickDefaultStabilizeMsec);
    n->get_parameter("goalkeeper.kick.default.exit_range", cfg_.kickDefaultExitRange);
    n->get_parameter("goalkeeper.kick.default.abort_when_ball_moved", cfg_.kickDefaultAbortWhenBallMoved);
    n->get_parameter("goalkeeper.kick.default.ball_move_threshold", cfg_.kickDefaultBallMoveThreshold);
    n->get_parameter("goalkeeper.kick.visual.min_msec", cfg_.kickVisualMinMsec);
    n->get_parameter("goalkeeper.kick.visual.max_msec", cfg_.kickVisualMaxMsec);
    n->get_parameter("goalkeeper.kick.visual.range", cfg_.kickVisualRange);
    n->get_parameter("goalkeeper.kick.visual.pre_delay_msec", cfg_.kickVisualPreDelayMsec);
    n->get_parameter("goalkeeper.kick.visual.post_delay_msec", cfg_.kickVisualPostDelayMsec);

    n->get_parameter("goalkeeper.team_ball.use_location_known", cfg_.teamBallUseLocationKnown);
    n->get_parameter("goalkeeper.team_ball.max_observation_age_msec", cfg_.teamBallMaxObservationAgeMsec);

    n->get_parameter("goalkeeper.perception.front_ball_filter_enabled", cfg_.perceptionFrontBallFilterEnabled);
    n->get_parameter("goalkeeper.perception.reject_behind_own_goal", cfg_.perceptionRejectBehindOwnGoal);
    n->get_parameter("goalkeeper.perception.local_ball_max_age_msec", cfg_.perceptionLocalBallMaxAgeMsec);
    n->get_parameter("goalkeeper.perception.close_ball_range", cfg_.perceptionCloseBallRange);
    n->get_parameter("goalkeeper.perception.close_ball_hold_msec", cfg_.perceptionCloseBallHoldMsec);
    n->get_parameter("goalkeeper.perception.behind_ball_recovery_range", cfg_.perceptionBehindBallRecoveryRange);
    n->get_parameter("goalkeeper.perception.behind_ball_hold_msec", cfg_.perceptionBehindBallHoldMsec);
    n->get_parameter("goalkeeper.perception.behind_ball_min_consecutive", cfg_.perceptionBehindBallMinConsecutive);
    n->get_parameter("goalkeeper.perception.monocular_aerial_correction_enabled", cfg_.perceptionMonocularAerialCorrectionEnabled);
    n->get_parameter("goalkeeper.perception.ball_diameter_m", cfg_.perceptionBallDiameterM);
    n->get_parameter("goalkeeper.perception.camera_fx", cfg_.perceptionCameraFx);
    n->get_parameter("goalkeeper.perception.camera_fy", cfg_.perceptionCameraFy);

    n->get_parameter("goalkeeper.prediction.enabled", cfg_.predictionEnabled);
    n->get_parameter("goalkeeper.prediction.filter_type", cfg_.predictionFilterType);
    n->get_parameter("goalkeeper.prediction.require_localization", cfg_.predictionRequireLocalization);
    n->get_parameter("goalkeeper.prediction.history_msec", cfg_.predictionHistoryMsec);
    n->get_parameter("goalkeeper.prediction.max_samples", cfg_.predictionMaxSamples);
    n->get_parameter("goalkeeper.prediction.min_samples", cfg_.predictionMinSamples);
    n->get_parameter("goalkeeper.prediction.min_span_msec", cfg_.predictionMinSpanMsec);
    n->get_parameter("goalkeeper.prediction.min_speed", cfg_.predictionMinSpeed);
    n->get_parameter("goalkeeper.prediction.max_speed", cfg_.predictionMaxSpeed);
    n->get_parameter("goalkeeper.prediction.min_toward_goal_speed", cfg_.predictionMinTowardGoalSpeed);
    n->get_parameter("goalkeeper.prediction.min_r_squared", cfg_.predictionMinRSquared);
    n->get_parameter("goalkeeper.prediction.max_residual", cfg_.predictionMaxResidual);
    n->get_parameter("goalkeeper.prediction.max_sample_jump", cfg_.predictionMaxSampleJump);
    n->get_parameter("goalkeeper.prediction.dynamic_jump_filter_enabled", cfg_.predictionDynamicJumpFilterEnabled);
    n->get_parameter("goalkeeper.prediction.max_sample_jump_margin", cfg_.predictionMaxSampleJumpMargin);
    n->get_parameter("goalkeeper.prediction.continuity_filter_enabled", cfg_.predictionContinuityFilterEnabled);
    n->get_parameter("goalkeeper.prediction.field_margin", cfg_.predictionFieldMargin);
    n->get_parameter("goalkeeper.prediction.reject_outside_field", cfg_.predictionRejectOutsideField);
    n->get_parameter("goalkeeper.prediction.min_ball_confidence", cfg_.predictionMinBallConfidence);
    n->get_parameter("goalkeeper.prediction.recency_weight", cfg_.predictionRecencyWeight);
    n->get_parameter("goalkeeper.prediction.deceleration", cfg_.predictionDeceleration);
    n->get_parameter("goalkeeper.prediction.imm_roll_accel_noise", cfg_.predictionImmRollAccelNoise);
    n->get_parameter("goalkeeper.prediction.imm_maneuver_accel_noise", cfg_.predictionImmManeuverAccelNoise);
    n->get_parameter("goalkeeper.prediction.imm_meas_noise_base", cfg_.predictionImmMeasNoiseBase);
    n->get_parameter("goalkeeper.prediction.imm_meas_noise_per_meter", cfg_.predictionImmMeasNoisePerMeter);
    n->get_parameter("goalkeeper.prediction.imm_max_intercept_std", cfg_.predictionImmMaxInterceptStd);
    n->get_parameter("goalkeeper.prediction.step_interval_msec", cfg_.predictionStepIntervalMsec);
    n->get_parameter("goalkeeper.prediction.step_count", cfg_.predictionStepCount);
    n->get_parameter("goalkeeper.prediction.goal_margin", cfg_.predictionGoalMargin);
    n->get_parameter("goalkeeper.prediction.min_time_to_block", cfg_.predictionMinTimeToBlock);
    n->get_parameter("goalkeeper.prediction.max_time_to_block", cfg_.predictionMaxTimeToBlock);
    n->get_parameter("goalkeeper.prediction.activation_hold_msec", cfg_.predictionActivationHoldMsec);
    n->get_parameter("goalkeeper.prediction.freeze_target_during_hold", cfg_.predictionFreezeTargetDuringHold);
    n->get_parameter("goalkeeper.prediction.post_block_claim_msec", cfg_.predictionPostBlockClaimMsec);

    n->get_parameter("goalkeeper.prediction.intercept.enabled", cfg_.interceptEnabled);
    n->get_parameter("goalkeeper.prediction.intercept.max_forward_distance", cfg_.interceptMaxForwardDistance);
    n->get_parameter("goalkeeper.prediction.intercept.front_max_forward_distance", cfg_.interceptFrontMaxForwardDistance);
    n->get_parameter("goalkeeper.prediction.intercept.front_min_forward_distance", cfg_.interceptFrontMinForwardDistance);
    n->get_parameter("goalkeeper.prediction.intercept.front_lateral_threshold", cfg_.interceptFrontLateralThreshold);
    n->get_parameter("goalkeeper.prediction.intercept.min_ball_separation", cfg_.interceptMinBallSeparation);
    n->get_parameter("goalkeeper.prediction.intercept.search_step", cfg_.interceptSearchStep);
    n->get_parameter("goalkeeper.prediction.intercept.robot_speed_min", cfg_.interceptRobotSpeedMin);
    n->get_parameter("goalkeeper.prediction.intercept.robot_speed_max", cfg_.interceptRobotSpeedMax);
    n->get_parameter("goalkeeper.prediction.intercept.measured_speed_gain", cfg_.interceptMeasuredSpeedGain);
    n->get_parameter("goalkeeper.prediction.intercept.safety_time_sec", cfg_.interceptSafetyTimeSec);
    n->get_parameter("goalkeeper.prediction.intercept.diagonal_vx_limit", cfg_.interceptDiagonalVxLimit);
    n->get_parameter("goalkeeper.prediction.intercept.front_vx_limit", cfg_.interceptFrontVxLimit);

    n->get_parameter("goalkeeper.prediction.block.vx_limit", cfg_.blockVxLimit);
    n->get_parameter("goalkeeper.prediction.block.vy_limit", cfg_.blockVyLimit);
    n->get_parameter("goalkeeper.prediction.block.vtheta_limit", cfg_.blockVthetaLimit);
    n->get_parameter("goalkeeper.prediction.block.position_gain", cfg_.blockPositionGain);
    n->get_parameter("goalkeeper.prediction.block.reaction_margin_sec", cfg_.blockReactionMarginSec);
    n->get_parameter("goalkeeper.prediction.block.target_tolerance", cfg_.blockTargetTolerance);
    n->get_parameter("goalkeeper.prediction.block.apply_min_velocity", cfg_.blockApplyMinVelocity);
    n->get_parameter("goalkeeper.prediction.block.urgent_time_sec", cfg_.blockUrgentTimeSec);
    n->get_parameter("goalkeeper.prediction.block.urgent_lateral_error", cfg_.blockUrgentLateralError);
    n->get_parameter("goalkeeper.prediction.block.urgent_vx_limit", cfg_.blockUrgentVxLimit);
    n->get_parameter("goalkeeper.prediction.block.urgent_vy_limit", cfg_.blockUrgentVyLimit);
    n->get_parameter("goalkeeper.prediction.block.urgent_vtheta_limit", cfg_.blockUrgentVthetaLimit);

    n->get_parameter("goalkeeper.telemetry.enabled", cfg_.telemetryEnabled);
    n->get_parameter("goalkeeper.telemetry.rate_hz", cfg_.telemetryRateHz);

    cfg_.clampToSafeRanges();
    state_.engine = cfg_.engine;
    state_.requestedKickType = cfg_.kickType;

    // Apply the model-specific limits in simulation or for the opt-in keeper.
    // Physical legacy instances retain the original BrainConfig limits.
    if (brain_->config) {
        if (brain_->get_parameter("use_sim_time").as_bool() ||
            brain_->config->useMujocoLocalization || isV2GoalkeeperActive()) {
            brain_->config->headYawLimitLeft = cfg_.headYawLimitLeft;
            brain_->config->headYawLimitRight = cfg_.headYawLimitRight;
            brain_->config->headPitchLimitUp = cfg_.headPitchLimitUp;
            brain_->config->headPitchLimitDown = cfg_.headPitchLimitDown;
            brain_->config->vxMin = cfg_.robotVxMin;
        } else {
            brain_->config->headYawLimitLeft = 1.1;
            brain_->config->headYawLimitRight = -1.1;
            brain_->config->headPitchLimitUp = 0.2;
        }
    }

    if (brain_->tree) {
        brain_->tree->setEntry<std::string>("goalkeeper_engine", cfg_.engine);
        brain_->tree->setEntry<std::string>("goalkeeper_v2_mode", cfg_.mode);
        std::string fallbackReason;
        state_.effectiveKickType = resolveEffectiveKickType(
            cfg_.kickType, state_.skills.visualKickAvailable, &fallbackReason);
        brain_->tree->setEntry<std::string>("goalie_kick_type", state_.effectiveKickType);
    }
}

bool GoalkeeperManager::isV2GoalkeeperActive() const
{
    if (!isV2Engine() || !brain_ || !brain_->tree) return false;
    return brain_->tree->getEntry<std::string>("player_role") == "goal_keeper";
}

void GoalkeeperManager::updateOdomVelocity(const Pose2D &odomPose, const rclcpp::Time &stamp)
{
    if (!state_.hasOdomSample) {
        state_.lastOdomSample = odomPose;
        state_.lastOdomSampleTime = stamp;
        state_.hasOdomSample = true;
        return;
    }

    const double dtMs = safeMsecDiff(stamp, state_.lastOdomSampleTime);
    if (!std::isfinite(dtMs) || dtMs < -1.0 || dtMs > 500.0) {
        state_.measuredOdomVel = {};
        state_.measuredOdomSpeed = 0.0;
        state_.lastOdomSample = odomPose;
        state_.lastOdomSampleTime = stamp;
        return;
    }
    if (dtMs <= 1.0) return;

    const double dtSec = dtMs / 1000.0;
    const double dxOdom = odomPose.x - state_.lastOdomSample.x;
    const double dyOdom = odomPose.y - state_.lastOdomSample.y;
    const double dtheta = toPInPI(odomPose.theta - state_.lastOdomSample.theta);

    // Guard against discontinuous pose resets (SelfLocate relocalization or sim reset):
    // ignore physically impossible velocities (> 3.5 m/s or > 8.0 rad/s) so measuredOdomVel
    // never spikes and corrupts momentum braking or adaptive reach speed.
    if (std::hypot(dxOdom, dyOdom) / dtSec > 3.5 || std::abs(dtheta) / dtSec > 8.0) {
        state_.measuredOdomVel = {};
        state_.measuredOdomSpeed = 0.0;
        state_.lastOdomSample = odomPose;
        state_.lastOdomSampleTime = stamp;
        return;
    }

    // Rotate odom displacement into robot frame using midpoint heading.
    const double midTheta = state_.lastOdomSample.theta + 0.5 * dtheta;
    const double c = std::cos(midTheta);
    const double s = std::sin(midTheta);
    const double rawVx = (c * dxOdom + s * dyOdom) / dtSec;
    const double rawVy = (-s * dxOdom + c * dyOdom) / dtSec;
    const double rawVt = dtheta / dtSec;

    constexpr double kTauSec = 0.08;
    const double alpha = 1.0 - std::exp(-dtSec / kTauSec);
    state_.measuredOdomVel.vx += alpha * (rawVx - state_.measuredOdomVel.vx);
    state_.measuredOdomVel.vy += alpha * (rawVy - state_.measuredOdomVel.vy);
    state_.measuredOdomVel.vtheta += alpha * (rawVt - state_.measuredOdomVel.vtheta);
    state_.measuredOdomSpeed = std::hypot(state_.measuredOdomVel.vx, state_.measuredOdomVel.vy);

    state_.lastOdomSample = odomPose;
    state_.lastOdomSampleTime = stamp;
}

void GoalkeeperManager::recordRpcRequest(const std::string &uuid, int64_t apiId)
{
    if (apiId != kApiIdVisualKick && apiId != kApiIdGetUp &&
        apiId != kApiIdGetUpWithMode && apiId != kApiIdRLKickBall &&
        apiId != kApiIdRLFancyKickBall && apiId != kApiIdShoot) {
        return;
    }
    std::lock_guard<std::mutex> lock(rpcMutex_);
    pendingRpcs_.emplace_back(uuid, apiId);
    while (pendingRpcs_.size() > 64) {
        pendingRpcs_.pop_front();
    }
}

void GoalkeeperManager::handleLocoApiResponse(const booster_msgs::msg::RpcRespMsg &msg)
{
    int64_t matchedApiId = -1;
    {
        std::lock_guard<std::mutex> lock(rpcMutex_);
        for (auto it = pendingRpcs_.begin(); it != pendingRpcs_.end(); ++it) {
            if (it->first == msg.uuid) {
                matchedApiId = it->second;
                pendingRpcs_.erase(it);
                break;
            }
        }
    }
    if (matchedApiId < 0) return;

    int status = 0;
    try {
        if (!msg.header.empty()) {
            const auto headerJson = nlohmann::json::parse(msg.header);
            if (headerJson.contains("status") && headerJson["status"].is_number_integer()) {
                status = headerJson["status"].get<int>();
            }
        }
    } catch (...) {
        return;
    }

    if (matchedApiId == kApiIdVisualKick) {
        state_.skills.lastVisualKickStatus = status;
        if (status == kRpcStatusServerRefused) {
            state_.skills.visualKickAvailable = false;
            state_.skills.visualKickRefusedSeen = true;
            ++state_.skills.visualKickRefusedCount;
            state_.skills.visualKickStatusReason = "rpc_501_skill_unimplemented";
            if (!loggedVisualKickFallback_) {
                loggedVisualKickFallback_ = true;
                RCLCPP_WARN(
                    brain_->get_logger(),
                    "[goalkeeper] Skill 'visual_kick' (api=%lld) refused with RPC status 501 by PumaSim/bridge. "
                    "Falling back to walking clearance ('default') while keeping goal defense active.",
                    static_cast<long long>(matchedApiId));
            }
            // Exit any active RLVisionKick immediately so goalkeeper never stalls.
            if (brain_->data) {
                brain_->data->shouldExitRLVisionKick = true;
            }
        } else if (status == 0) {
            state_.skills.visualKickAvailable = true;
            state_.skills.visualKickStatusReason = "rpc_0_ok";
        }
    } else if (matchedApiId == kApiIdGetUp || matchedApiId == kApiIdGetUpWithMode) {
        state_.skills.lastGetUpStatus = status;
        if (status == kRpcStatusServerRefused) {
            state_.skills.getUpAvailable = false;
            state_.skills.getUpRefusedSeen = true;
            ++state_.skills.getUpRefusedCount;
            state_.skills.getUpStatusReason = "rpc_501_skill_unimplemented";
            if (!loggedGetUpUnavailable_) {
                loggedGetUpUnavailable_ = true;
                RCLCPP_WARN(
                    brain_->get_logger(),
                    "[goalkeeper] Skill 'get_up' (api=%lld) refused with RPC status 501 by PumaSim/bridge. "
                    "Logging unavailability and continuing goalkeeper loop safely.",
                    static_cast<long long>(matchedApiId));
            }
        } else if (status == 0) {
            state_.skills.getUpAvailable = true;
            state_.skills.getUpStatusReason = "rpc_0_ok";
        }
    }
}

void GoalkeeperManager::updateRecoveryAvailability(bool isAvailable)
{
    state_.skills.getUpAvailable = isAvailable;
    if (isAvailable) {
        state_.skills.getUpStatusReason = "skill_status_available";
    } else if (!state_.skills.getUpRefusedSeen) {
        state_.skills.getUpStatusReason = "unavailable_in_skill_status";
    }
}

void GoalkeeperManager::recordVelocityCommand(const VelocityCommand &requested,
                                              const VelocityCommand &sent)
{
    const auto now = brain_->monotonicNow();
    state_.requestedCmd = requested;
    state_.sentCmd = sent;
    state_.lastCmdTime = now;

    const bool nonZero =
        std::abs(sent.vx) > 1e-3 || std::abs(sent.vy) > 1e-3 || std::abs(sent.vtheta) > 1e-3;
    auto &rx = state_.reaction;
    if (rx.pending && !rx.hasFirstCommand && nonZero) {
        rx.hasFirstCommand = true;
        rx.firstCommandAt = now;
        rx.firstNonZeroCmd = sent;
        rx.decisionToCommandMsec = safeMsecDiff(now, rx.decisionChangedAt);
        rx.stage = "waiting_motion";
    } else if (rx.pending && rx.hasFirstCommand && !rx.hasMotion && !nonZero) {
        rx.stage = "command_stopped_before_motion";
    }
}

bool GoalkeeperManager::isFieldFilterReady() const
{
    if (!brain_ || !brain_->tree || !brain_->data || !brain_->config) return false;
    if (!brain_->tree->getEntry<bool>("odom_calibrated")) return false;
    const auto &fd = brain_->config->fieldDimensions;
    const auto &pose = brain_->data->robotPoseToField;
    return std::isfinite(pose.x) && std::isfinite(pose.y) &&
           std::abs(pose.x) <= fd.length / 2.0 + cfg_.predictionFieldMargin + 1.0 &&
           std::abs(pose.y) <= fd.width / 2.0 + cfg_.predictionFieldMargin + 1.0;
}

std::vector<Point2D> GoalkeeperManager::collectBlockingRobotsField() const
{
    std::vector<Point2D> out;
    if (!brain_ || !brain_->data || !brain_->config) return out;
    const auto now = brain_->monotonicNow();

    // 1. Fresh visually detected robots (opponents + teammates visible in camera)
    for (const auto &r : brain_->data->getRobots()) {
        if (r.label != "Opponent" && r.label != "Person") continue;
        if (!std::isfinite(r.posToField.x) || !std::isfinite(r.posToField.y)) continue;
        if (std::isfinite(r.range) && r.range < 0.25) continue;
        const double ageMs = safeMsecDiff(now, r.timePoint);
        if (std::isfinite(ageMs) && ageMs >= -50.0 && ageMs <= 900.0) {
            out.push_back({r.posToField.x, r.posToField.y});
        }
    }

    // 2. Alive teammates from UDP (covers teammates outside camera FOV or partially missed),
    // deduplicated within 0.45 m of vision detections.
    const auto tmSnap = brain_->data->snapshotTeamStatuses();
    const int numPlayers = std::clamp(brain_->config->numOfPlayers, 1, HL_MAX_NUM_PLAYERS);
    for (int idx = 0; idx < numPlayers; ++idx) {
        const int pid = idx + 1;
        if (pid == brain_->config->playerId) continue;
        if (brain_->data->penalty[idx] != PENALTY_NONE) continue;
        const auto &tm = tmSnap[static_cast<std::size_t>(idx)];
        if (!tm.isAlive) continue;
        const double ageMs = safeMsecDiff(now, tm.timeLastCom);
        if (!std::isfinite(ageMs) || ageMs < -50.0 || ageMs > 1500.0) continue;
        if (!std::isfinite(tm.robotPoseToField.x) || !std::isfinite(tm.robotPoseToField.y)) continue;
        const Point2D pt{tm.robotPoseToField.x, tm.robotPoseToField.y};
        bool duplicate = false;
        for (const auto &existing : out) {
            if (std::hypot(existing.x - pt.x, existing.y - pt.y) < 0.45) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            out.push_back(pt);
        }
    }
    return out;
}

double GoalkeeperManager::localBallAgeMsec(const rclcpp::Time &now) const
{
    if (!brain_ || !brain_->data) return std::numeric_limits<double>::infinity();
    return safeMsecDiff(now, brain_->data->ball.timePoint);
}

bool GoalkeeperManager::isLocalBallFresh(const rclcpp::Time &now) const
{
    const double ageMs = localBallAgeMsec(now);
    return std::isfinite(ageMs) &&
           ageMs >= -50.0 &&
           ageMs <= cfg_.perceptionLocalBallMaxAgeMsec;
}

void GoalkeeperManager::expireStaleLocalPerception(const rclcpp::Time &now)
{
    const double localAgeMs = localBallAgeMsec(now);
    state_.localBallAgeMsec = localAgeMs;

    if (!isLocalBallFresh(now)) {
        brain_->data->ballDetected = false;
        brain_->data->ball.boundingBox = {};
        brain_->tree->setEntry<bool>("ball_location_known", false);
        brain_->tree->setEntry<bool>("ball_out", false);
        lastBallAerial_ = false;
        lastBallEstimatedZ_ = 0.5 * std::max(0.10, cfg_.perceptionBallDiameterM);
        state_.aerialBallDetected = false;
        state_.estimatedBallZ = lastBallEstimatedZ_;
        state_.trackingCentered = false;
        double lostMsec = 1000.0;
        brain_->get_parameter("strategy.ball_lost_msecs", lostMsec);
        brain_->data->lose_ball = std::isfinite(localAgeMs) && localAgeMs > lostMsec;
    }

    // Expire rawBall visibility and rear-recovery hold independently using rawBall.timePoint.
    const double rawAgeMs = safeMsecDiff(now, state_.rawBall.timePoint);
    if (!std::isfinite(rawAgeMs) || rawAgeMs < -50.0 ||
        rawAgeMs > cfg_.perceptionLocalBallMaxAgeMsec) {
        state_.rawBall.currentlySeen = false;
        consecutiveBehindFrames_ = 0;
    }
    if (!std::isfinite(rawAgeMs) || rawAgeMs < -50.0 ||
        rawAgeMs > cfg_.perceptionBehindBallHoldMsec) {
        state_.rawBall.behind = false;
    }
}

bool GoalkeeperManager::processBallDetections(const std::vector<GameObject> &ballObjs)
{
    if (!isV2GoalkeeperActive()) return false;

    const auto now = brain_->monotonicNow();
    rclcpp::Time latestLocalObsTime = brain_->data->ball.timePoint;
    if (state_.rawBall.timePoint.nanoseconds() > 0 &&
        (latestLocalObsTime.nanoseconds() <= 0 ||
         (state_.rawBall.timePoint.get_clock_type() == latestLocalObsTime.get_clock_type() &&
          state_.rawBall.timePoint > latestLocalObsTime))) {
        latestLocalObsTime = state_.rawBall.timePoint;
    }

    // Respect goalkeeper's own freshness and ordering contract: reject invalid,
    // expired (> perceptionLocalBallMaxAgeMsec), or out-of-order ball detections
    // before they can refresh ball_location_known, rawBall, or the trajectory filter.
    std::vector<GameObject> freshBallObjs;
    freshBallObjs.reserve(ballObjs.size());
    for (const auto &obj : ballObjs) {
        if (brain_time::isObservationFreshAndOrdered(
                obj.timePoint, latestLocalObsTime, now, cfg_.perceptionLocalBallMaxAgeMsec)) {
            freshBallObjs.push_back(obj);
        }
    }
    if (!ballObjs.empty() && freshBallObjs.empty()) {
        // Keep an unexpired, newer valid observation intact, but invalidate stale
        // direct detection, bounding box, and raw visibility once their window lapses.
        expireStaleLocalPerception(now);
        return true;
    }

    BallFilterConfig fcfg{};
    fcfg.minConfidence = std::min(brain_->config->ballConfidenceThreshold, cfg_.predictionMinBallConfidence);
    fcfg.frontBallFilterEnabled = cfg_.perceptionFrontBallFilterEnabled;
    fcfg.rejectOutsideField = cfg_.predictionRejectOutsideField;
    fcfg.rejectBehindOwnGoal = cfg_.perceptionRejectBehindOwnGoal;
    fcfg.fieldFilterReady = isFieldFilterReady();
    fcfg.field = brain_->config->fieldDimensions;
    fcfg.fieldMargin = cfg_.predictionFieldMargin;
    fcfg.continuityFilterEnabled = cfg_.predictionEnabled && cfg_.predictionContinuityFilterEnabled;
    fcfg.hasPreviousBall = brain_->tree->getEntry<bool>("ball_location_known") &&
                           brain_->data->ball.timePoint.nanoseconds() > 0;
    fcfg.previousBallField = brain_->data->ball.posToField;
    fcfg.previousBallAgeMsec = safeMsecDiff(now, brain_->data->ball.timePoint);
    fcfg.continuityWindowMsec = std::clamp(cfg_.predictionHistoryMsec, 100.0, 250.0);
    fcfg.maxSampleJump = cfg_.predictionMaxSampleJump;
    fcfg.dynamicJumpFilterEnabled = cfg_.predictionDynamicJumpFilterEnabled;
    fcfg.maxBallSpeed = cfg_.predictionMaxSpeed;
    fcfg.jumpMargin = cfg_.predictionMaxSampleJumpMargin;

    // Pre-apply RoboCup-legal monocular RGB aerial correction BEFORE field-boundary
    // and jump filters so mid-air balls (whose raw ground-plane projection shoots
    // outside the field) are pulled back onto the field first.
    std::vector<GameObject> preppedObjs = freshBallObjs;
    std::vector<bool> aerialFlags(preppedObjs.size(), false);
    std::vector<double> aerialZ(preppedObjs.size(), 0.5 * std::max(0.10, cfg_.perceptionBallDiameterM));
    MonocularAerialConfig acfg{};
    acfg.enabled = cfg_.perceptionMonocularAerialCorrectionEnabled;
    acfg.camPixX = brain_->config->camPixX;
    acfg.camPixY = brain_->config->camPixY;
    acfg.camAngleXRad = brain_->config->camAngleX;
    acfg.camAngleYRad = brain_->config->camAngleY;
    acfg.fxOverride = cfg_.perceptionCameraFx;
    acfg.fyOverride = cfg_.perceptionCameraFy;
    acfg.cameraHeightZ = brain_->config->robotHeight;
    acfg.ballDiameterM = cfg_.perceptionBallDiameterM;
    if (brain_->config->robotHeight <= 0.90) {
        // Shorter K1 camera (0.80 m) has smaller (camZ - R) = 0.69 m, so slight bbox padding
        // on 4-5 m flat ground shots can otherwise reach s~0.62 -> z~0.36 m. Require stronger
        // scale contraction (s < 0.54, z >= 0.44 m) so flat ground shots stay aer=0 while true
        // parabolic lobs (>0.8 m) still trigger monocular aerial correction reliably.
        acfg.maxScaleRatioTrigger = 0.54;
        acfg.minAerialZ = 0.44;
    }

    std::vector<BoundingBox> recentRobotBoxes;
    for (const auto &r : brain_->data->getRobots()) {
        if (r.label != "Opponent" && r.label != "Person") continue;
        const double rAgeMs = safeMsecDiff(now, r.timePoint);
        if (std::isfinite(rAgeMs) && rAgeMs >= -50.0 && rAgeMs <= 250.0) {
            recentRobotBoxes.push_back(r.boundingBox);
        }
    }

    const double halfWid = brain_->config->fieldDimensions.width / 2.0;
    for (std::size_t i = 0; i < preppedObjs.size(); ++i) {
        auto &cand = preppedObjs[i];
        // Guard against false aerial detections on stadium sideline wall banners (e.g. printed
        // RoboCup ball logos outside the touchline): never pull an out-of-touchline low-confidence
        // detection inward onto the field via monocular aerial scaling.
        const bool likelyWallBanner =
            fcfg.fieldFilterReady &&
            std::isfinite(cand.posToField.y) &&
            std::abs(cand.posToField.y) > halfWid + 0.70;
        if (likelyWallBanner) {
            continue;
        }
        // Guard against partially occluded ground balls overlapping a robot's legs/torso:
        // clipped ball boxes shrink apparent diameter and must not trigger aerial rescaling.
        if (!recentRobotBoxes.empty() &&
            isBoundingBoxOccludedByAny(cand.boundingBox, recentRobotBoxes, 0.25)) {
            continue;
        }
        // If vision_node already produced a 3D monocular aerial ray projection (z > 0.25m),
        // keep it directly instead of scaling a second time.
        if (std::isfinite(cand.posToRobot.z) && cand.posToRobot.z > 0.25) {
            aerialFlags[i] = true;
            aerialZ[i] = cand.posToRobot.z;
            brain_->updateFieldPos(cand);
            cand.pitchToRobot = std::atan2(
                acfg.cameraHeightZ - cand.posToRobot.z,
                std::max(0.15, cand.range));
            continue;
        }
        const double aerialConfGate = (brain_->config->robotHeight > 0.90) ? 45.0 : 65.0;
        if (cand.confidence < aerialConfGate) {
            continue;
        }
        const MonocularAerialResult aerial = correctMonocularAerialBall(
            cand.boundingBox, cand.posToRobot, acfg);
        aerialFlags[i] = aerial.corrected;
        aerialZ[i] = aerial.estimatedZ;
        if (aerial.corrected) {
            cand.posToRobot.x = aerial.correctedRobotX;
            cand.posToRobot.y = aerial.correctedRobotY;
            cand.posToRobot.z = aerial.estimatedZ;
            brain_->updateFieldPos(cand);
            cand.pitchToRobot = std::atan2(
                acfg.cameraHeightZ - aerial.estimatedZ,
                std::max(0.15, cand.range));
        }
    }

    const BallFilterOutput filtered = filterGoalkeeperBallDetections(preppedObjs, fcfg);

    // Layer 1: Raw ball recovery diagnostics (does not touch data->ball).
    // Require consecutive behind detections (unless previous ball was already close) so a
    // single far-range projection outlier cannot abort an active block_shot.
    if (filtered.rawBestIndex >= 0) {
        const auto &raw = preppedObjs[filtered.rawBestIndex];
        if (filtered.rawBehind) {
            ++consecutiveBehindFrames_;
        } else {
            consecutiveBehindFrames_ = 0;
        }
        const bool prevWasClose =
            brain_->tree->getEntry<bool>("ball_location_known") &&
            std::isfinite(brain_->data->ball.range) &&
            brain_->data->ball.range <= 1.0;
        const bool confirmedBehind =
            filtered.rawBehind &&
            (consecutiveBehindFrames_ >= cfg_.perceptionBehindBallMinConsecutive || prevWasClose);

        state_.rawBall.currentlySeen = true;
        state_.rawBall.behind = confirmedBehind;
        state_.rawBall.range = raw.range;
        state_.rawBall.yaw = raw.yawToRobot;
        state_.rawBall.robotX = raw.posToRobot.x;
        state_.rawBall.robotY = raw.posToRobot.y;
        state_.rawBall.confidence = raw.confidence;
        state_.rawBall.timePoint = raw.timePoint.nanoseconds() > 0 ? raw.timePoint : now;
    } else {
        consecutiveBehindFrames_ = 0;
        state_.rawBall.currentlySeen = false;
    }

    // Update rejection counters
    if (filtered.rejectedBehindCount > 0) {
        state_.rejections.behindBallCount += filtered.rejectedBehindCount;
        state_.rejections.lastBehindBallRobotX = filtered.lastRejectedPoint.x;
        state_.rejections.lastBehindBallRobotY = filtered.lastRejectedPoint.y;
        state_.rejections.lastBehindBallRange = std::hypot(filtered.lastRejectedPoint.x, filtered.lastRejectedPoint.y);
        state_.rejections.lastBehindBallConfidence = filtered.lastRejectedConfidence;
    }
    if (filtered.rejectedOutsideFieldCount > 0) {
        state_.rejections.outsideFieldCount += filtered.rejectedOutsideFieldCount;
        state_.rejections.lastOutsideFieldX = filtered.lastRejectedPoint.x;
        state_.rejections.lastOutsideFieldY = filtered.lastRejectedPoint.y;
        state_.rejections.lastOutsideFieldConfidence = filtered.lastRejectedConfidence;
    }
    if (filtered.rejectedBehindOwnGoalCount > 0) {
        state_.rejections.behindOwnGoalCount += filtered.rejectedBehindOwnGoalCount;
    }
    if (filtered.rejectedJumpCount > 0) {
        state_.rejections.localJumpCount += filtered.rejectedJumpCount;
        state_.rejections.lastLocalJumpDistance = filtered.lastJumpDistance;
        state_.rejections.lastLocalJumpAllowed = filtered.lastJumpAllowed;
        state_.rejections.lastLocalJumpX = filtered.lastRejectedPoint.x;
        state_.rejections.lastLocalJumpY = filtered.lastRejectedPoint.y;
    }

    // Layer 2: Accepted frontal ball (already aerial-corrected above)
    if (filtered.acceptedBestIndex >= 0) {
        const std::size_t idx = static_cast<std::size_t>(filtered.acceptedBestIndex);
        GameObject accepted = preppedObjs[idx];
        lastBallAerial_ = aerialFlags[idx];
        lastBallEstimatedZ_ = aerialZ[idx];
        state_.aerialBallDetected = aerialFlags[idx];
        state_.estimatedBallZ = aerialZ[idx];
        if (aerialFlags[idx]) {
            ++state_.aerialCorrectionCount;
        }

        brain_->data->ballDetected = true;
        brain_->data->ball = accepted;
        brain_->tree->setEntry<bool>("ball_location_known", true);
        brain_->updateBallOut();
        recordBallObservation(brain_->data->ball);
        brain_->data->lose_ball = false;
        state_.hasLastValidBall = true;
        state_.lastValidBallField = accepted.posToField;
        state_.lastValidBallTime = now;
        if (state_.lastPrediction.fitComputed) {
            state_.lastValidBallVel = {
                state_.lastPrediction.velocityX,
                state_.lastPrediction.velocityY,
            };
        }
    } else {
        lastBallAerial_ = false;
        state_.aerialBallDetected = false;
        brain_->data->ballDetected = false;
        brain_->data->ball.boundingBox = {};
        const double ageMs = safeMsecDiff(now, brain_->data->ball.timePoint);
        double lostMsec = 1000.0;
        brain_->get_parameter("strategy.ball_lost_msecs", lostMsec);
        brain_->data->lose_ball = std::isfinite(ageMs) && ageMs > lostMsec;
    }

    if (brain_->tree->getEntry<bool>("ball_location_known")) {
        brain_->data->robotBallAngleToField = std::atan2(
            brain_->data->ball.posToField.y - brain_->data->robotPoseToField.y,
            brain_->data->ball.posToField.x - brain_->data->robotPoseToField.x);
    } else if (brain_->tree->getEntry<bool>("tm_ball_pos_reliable")) {
        brain_->data->robotBallAngleToField = std::atan2(
            brain_->data->tmBall.posToField.y - brain_->data->robotPoseToField.y,
            brain_->data->tmBall.posToField.x - brain_->data->robotPoseToField.x);
    } else {
        brain_->data->robotBallAngleToField = 0.0;
    }
    return true;
}

void GoalkeeperManager::recordBallObservation(const GameObject &ball)
{
    if (!cfg_.predictionEnabled) return;
    if (!std::isfinite(ball.posToField.x) || !std::isfinite(ball.posToField.y)) return;

    const auto &fd = brain_->config->fieldDimensions;
    const double halfLen = fd.length / 2.0 + cfg_.predictionFieldMargin;
    const double halfWid = fd.width / 2.0 + cfg_.predictionFieldMargin;
    if (cfg_.predictionRejectOutsideField && isFieldFilterReady() &&
        (std::abs(ball.posToField.x) > halfLen || std::abs(ball.posToField.y) > halfWid)) {
        std::lock_guard<std::mutex> lock(obsMutex_);
        observations_.clear();
        return;
    }
    if (ball.confidence < cfg_.predictionMinBallConfidence) return;

    const auto now = brain_->monotonicNow();
    if (ball.timePoint.nanoseconds() <= 0 || ball.timePoint.get_clock_type() != now.get_clock_type()) {
        return;
    }
    const rclcpp::Time obsTime = ball.timePoint;
    const double tSec = obsTime.seconds();
    if (!std::isfinite(tSec)) return;

    const double detLatency = safeMsecDiff(now, obsTime);
    if (!std::isfinite(detLatency) || detLatency < -50.0 || detLatency > cfg_.perceptionLocalBallMaxAgeMsec) {
        return;
    }
    if (detLatency >= 0.0 && detLatency < 2000.0) {
        state_.estimatedDetectionLatencyMsec = detLatency;
    }

    std::lock_guard<std::mutex> lock(obsMutex_);
    bool kickImpulseReset = false;
    Observation kickStartPrev{};
    if (!observations_.empty()) {
        const auto &prev = observations_.back();
        const double dt = tSec - prev.timeSec;
        // Out-of-order or duplicate timestamp: ignore without wiping valid trajectory.
        // True /clock backward resets are handled explicitly in onSimClockReset().
        if (dt <= 1e-4) {
            return;
        }
    }
    if (!observations_.empty()) {
        const auto &prev = observations_.back();
        const double dt = tSec - prev.timeSec;
        const double jump = std::hypot(ball.posToField.x - prev.x, ball.posToField.y - prev.y);
        const double allowed = computeAllowedSampleJump(
            dt,
            cfg_.predictionMaxSampleJump,
            cfg_.predictionDynamicJumpFilterEnabled,
            cfg_.predictionMaxSpeed,
            cfg_.predictionMaxSampleJumpMargin);
        state_.lastSampleJump = jump;
        state_.lastAllowedSampleJump = allowed;
        const double towardGoalDx = prev.x - ball.posToField.x;
        const bool groundKickImpulse =
            !lastBallAerial_ &&
            observations_.size() >= 3 &&
            state_.lastPrediction.speed < 0.80 &&
            towardGoalDx >= 0.20 &&
            jump >= 0.22 &&
            (jump / dt) >= 4.4;
        const bool dropoutReappearanceImpulse =
            dt >= 0.18 &&
            dt <= 0.95 &&
            towardGoalDx >= 0.50 &&
            std::abs(ball.posToField.y) <= (fd.goalWidth / 2.0 + 0.85) &&
            (jump / dt) >= 2.2;
        if (dt > 1.25 || (cfg_.predictionContinuityFilterEnabled && jump > allowed && !dropoutReappearanceImpulse)) {
            observations_.clear();
            immTracker_.reset();
        } else if (groundKickImpulse || dropoutReappearanceImpulse) {
            // Reset collapsed/stale EKF covariance on either:
            // (a) a fast ground kick from rest (>= 4.4 m/s advancing >= 20 cm toward own goal), or
            // (b) a shot occluded behind a robot or airborne reappearing >= 0.50 m closer to own goal
            //     after a 0.18-0.95 s dropout (>= 2.2 m/s).
            // Seeding directly with the (prev, current) pair wins ~150-300 ms of reaction time.
            kickImpulseReset = true;
            kickStartPrev = prev;
            observations_.clear();
            immTracker_.reset();
        }
    }

    ImmFilterConfig immCfg{};
    immCfg.deceleration = cfg_.predictionDeceleration;
    immCfg.rollAccelNoise = cfg_.predictionImmRollAccelNoise;
    immCfg.maneuverAccelNoise = cfg_.predictionImmManeuverAccelNoise;
    immCfg.measNoiseBase = cfg_.predictionImmMeasNoiseBase;
    immCfg.measNoisePerMeter = cfg_.predictionImmMeasNoisePerMeter;
    immCfg.maxInterceptStd = cfg_.predictionImmMaxInterceptStd;
    immCfg.resetGapSec = 1.15;
    if (kickImpulseReset) {
        const double prevRange = std::hypot(
            kickStartPrev.x - brain_->data->robotPoseToField.x,
            kickStartPrev.y - brain_->data->robotPoseToField.y);
        immTracker_.update(
            kickStartPrev.timeSec, kickStartPrev.x, kickStartPrev.y, prevRange, false, immCfg);
        observations_.push_back(kickStartPrev);
    }
    immTracker_.update(tSec, ball.posToField.x, ball.posToField.y, ball.range, lastBallAerial_, immCfg);

    observations_.push_back({tSec, ball.posToField.x, ball.posToField.y});
    const double maxHistSec = std::max(0.20, cfg_.predictionHistoryMsec / 1000.0);
    while (!observations_.empty() && (tSec - observations_.front().timeSec) > maxHistSec) {
        observations_.pop_front();
    }
    while (static_cast<int>(observations_.size()) > cfg_.predictionMaxSamples) {
        observations_.pop_front();
    }
}

bool GoalkeeperManager::updateBallMemory()
{
    if (!isV2GoalkeeperActive()) return false;

    const auto now = brain_->monotonicNow();
    expireStaleLocalPerception(now);

    const bool localKnown = brain_->tree->getEntry<bool>("ball_location_known");
    const bool tmReliable = brain_->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (localKnown) {
        brain_->updateRelativePos(brain_->data->ball);
        brain_->data->robotBallAngleToField = std::atan2(
            brain_->data->ball.posToField.y - brain_->data->robotPoseToField.y,
            brain_->data->ball.posToField.x - brain_->data->robotPoseToField.x);
    }
    if (tmReliable) {
        brain_->updateRelativePos(brain_->data->tmBall);
        if (!localKnown) {
            brain_->data->robotBallAngleToField = std::atan2(
                brain_->data->tmBall.posToField.y - brain_->data->robotPoseToField.y,
                brain_->data->tmBall.posToField.x - brain_->data->robotPoseToField.x);
        }
    }
    if (!localKnown && !tmReliable) {
        brain_->data->robotBallAngleToField = 0.0;
    }

    if (brain_->data->ballDetected) {
        state_.activeBallSource = "direct_local";
    } else if (localKnown) {
        state_.activeBallSource = "local_memory";
    } else if (tmReliable) {
        state_.activeBallSource = "team";
    } else {
        state_.activeBallSource = "none";
    }

    const double effectiveRange = localKnown
        ? brain_->data->ball.range
        : (tmReliable ? brain_->data->tmBall.range : 0.0);
    brain_->tree->setEntry<double>("ball_range", effectiveRange);

    brain_->log->setTimeNow();
    brain_->log->logBall(
        "field/ball",
        brain_->data->ball.posToField,
        brain_->data->ballDetected ? 0x00FF00FF : 0x006600FF,
        brain_->data->ballDetected,
        localKnown);
    brain_->log->logBall(
        "field/tmBall",
        brain_->data->tmBall.posToField,
        0xFFFF00FF,
        tmReliable,
        tmReliable);

    return true;
}

void GoalkeeperManager::updatePrediction()
{
    if (!isV2GoalkeeperActive()) return;

    const auto now = brain_->monotonicNow();
    const auto &fd = brain_->config->fieldDimensions;
    const double blockLineX = computeBlockLineX(fd, cfg_.blockingDistToGoalline);
    state_.blockLineX = blockLineX;

    const bool localized = brain_->tree->getEntry<bool>("odom_calibrated");
    if (!cfg_.predictionEnabled || (cfg_.predictionRequireLocalization && !localized)) {
        {
            std::lock_guard<std::mutex> lock(obsMutex_);
            observations_.clear();
            immTracker_.reset();
        }
        state_.recentObservations.clear();
        state_.lastPrediction = {};
        state_.lastPrediction.reason = cfg_.predictionEnabled ? "localization_required" : "disabled";
        state_.currentThreat = false;
        state_.heldThreat = false;
        state_.predictionActiveThreat = false;
        state_.postBlockClearance = false;
        state_.timeToInterceptSec = std::numeric_limits<double>::infinity();
        brain_->data->ballWillBreach = false;
        brain_->data->reliableBallPredict = false;
        clearBlockTargetCache();
        return;
    }

    std::vector<Observation> snap;
    ImmBallTracker immSnap;
    {
        std::lock_guard<std::mutex> lock(obsMutex_);
        const double nowSec = now.seconds();
        const double maxHistSec = std::max(0.20, cfg_.predictionHistoryMsec / 1000.0);
        while (!observations_.empty() && (nowSec - observations_.front().timeSec) > maxHistSec) {
            observations_.pop_front();
        }
        if (observations_.empty() && immTracker_.isInitialized() &&
            (nowSec - immTracker_.lastTimeSec()) > std::max(1.15, maxHistSec)) {
            immTracker_.reset();
        }
        snap.assign(observations_.begin(), observations_.end());
        immSnap = immTracker_;
    }
    state_.recentObservations = snap;
    const std::vector<Point2D> knownRobots = collectBlockingRobotsField();

    PredictionConfig pcfg{};
    pcfg.minSamples = static_cast<std::size_t>(cfg_.predictionMinSamples);
    pcfg.minSpanSec = cfg_.predictionMinSpanMsec / 1000.0;
    pcfg.minSpeed = cfg_.predictionMinSpeed;
    pcfg.maxSpeed = cfg_.predictionMaxSpeed;
    pcfg.minTowardGoalSpeed = cfg_.predictionMinTowardGoalSpeed;
    pcfg.minRSquared = cfg_.predictionMinRSquared;
    pcfg.maxResidual = cfg_.predictionMaxResidual;
    pcfg.recencyWeight = cfg_.predictionRecencyWeight;
    pcfg.deceleration = cfg_.predictionDeceleration;
    pcfg.stepSec = cfg_.predictionStepIntervalMsec / 1000.0;
    pcfg.stepCount = static_cast<std::size_t>(std::max(1, cfg_.predictionStepCount));
    pcfg.blockLineX = blockLineX;
    pcfg.goalHalfWidth = fd.goalWidth / 2.0;
    pcfg.goalMargin = cfg_.predictionGoalMargin;
    pcfg.minTimeToBlock = cfg_.predictionMinTimeToBlock;
    pcfg.maxTimeToBlock = cfg_.predictionMaxTimeToBlock;

    const bool useImm = (cfg_.predictionFilterType != "wls");
    state_.predictionFilterMode = useImm ? "imm_ekf" : "wls";
    double interceptYStd = 0.0;
    PredictionResult pred;
    if (useImm) {
        ImmFilterConfig immCfg{};
        immCfg.deceleration = cfg_.predictionDeceleration;
        immCfg.rollAccelNoise = cfg_.predictionImmRollAccelNoise;
        immCfg.maneuverAccelNoise = cfg_.predictionImmManeuverAccelNoise;
        immCfg.measNoiseBase = cfg_.predictionImmMeasNoiseBase;
        immCfg.measNoisePerMeter = cfg_.predictionImmMeasNoisePerMeter;
        immCfg.maxInterceptStd = cfg_.predictionImmMaxInterceptStd;
        immCfg.resetGapSec = 1.15;
        pred = immSnap.predictTrajectory(pcfg, immCfg, &interceptYStd);
        state_.immManeuverProb = immSnap.maneuverProbability();
        state_.interceptYStd = interceptYStd;
    } else {
        pred = predictBallTrajectory(snap, pcfg);
        state_.immManeuverProb = 0.0;
        state_.interceptYStd = 0.0;
    }
    state_.lastPrediction = pred;

    double obsAgeSec = std::numeric_limits<double>::infinity();
    if (!snap.empty()) {
        obsAgeSec = std::max(0.0, now.seconds() - snap.back().timeSec);
        state_.lastObservationAgeMsec = obsAgeSec * 1000.0;
    } else {
        state_.lastObservationAgeMsec = std::numeric_limits<double>::infinity();
    }

    // Export estimated ball velocity to BrainData for Rerun/diagnostics.
    if (pred.fitComputed) {
        brain_->data->ballEstVelX = pred.velocityX;
        brain_->data->ballEstVelY = pred.velocityY;
        brain_->data->ballEstSpeed = pred.speed;
        brain_->data->ballEstIsRolling = pred.speed >= cfg_.predictionMinSpeed;
    } else {
        brain_->data->ballEstVelX = 0.0;
        brain_->data->ballEstVelY = 0.0;
        brain_->data->ballEstSpeed = 0.0;
        brain_->data->ballEstIsRolling = false;
    }

    const double remainingSec = pred.threatensGoal && std::isfinite(obsAgeSec)
        ? (pred.timeToBlock - obsAgeSec)
        : std::numeric_limits<double>::infinity();
    const bool currentThreat = pred.threatensGoal &&
                               std::isfinite(remainingSec) &&
                               remainingSec >= 0.0 &&
                               remainingSec <= cfg_.predictionMaxTimeToBlock;

    const double rawBallAgeMs = safeMsecDiff(now, state_.rawBall.timePoint);
    state_.ballClearlyBehind =
        state_.rawBall.behind &&
        std::isfinite(rawBallAgeMs) &&
        rawBallAgeMs >= -50.0 &&
        rawBallAgeMs <= cfg_.perceptionBehindBallHoldMsec &&
        state_.rawBall.range <= cfg_.perceptionBehindBallRecoveryRange;

    // Check whether any detected or teammate robot currently blocks our sightline
    // to the ball's extrapolated field position (used for occlusion-aware threat hold
    // and sightline peek unmasking).
    const auto &gkPose = brain_->data->robotPoseToField;
    const double lastValidAgeMs = state_.hasLastValidBall
        ? safeMsecDiff(now, state_.lastValidBallTime)
        : std::numeric_limits<double>::infinity();
    const bool hasBallRef =
        !snap.empty() ||
        brain_->tree->getEntry<bool>("tm_ball_pos_reliable") ||
        (state_.hasLastValidBall && std::isfinite(lastValidAgeMs) &&
         lastValidAgeMs >= -50.0 && lastValidAgeMs <= 4500.0);
    Point2D expectedBallNow{brain_->data->ball.posToField.x, brain_->data->ball.posToField.y};
    if (!snap.empty() && std::isfinite(obsAgeSec)) {
        const double leadSec = std::clamp(obsAgeSec, 0.0, 1.0);
        expectedBallNow.x = snap.back().x + (pred.fitComputed ? pred.velocityX * leadSec : 0.0);
        expectedBallNow.y = snap.back().y + (pred.fitComputed ? pred.velocityY * leadSec : 0.0);
    } else if (brain_->tree->getEntry<bool>("tm_ball_pos_reliable")) {
        expectedBallNow = {brain_->data->tmBall.posToField.x, brain_->data->tmBall.posToField.y};
    } else if (state_.hasLastValidBall) {
        const double leadSec = std::clamp(lastValidAgeMs / 1000.0, 0.0, 0.85);
        expectedBallNow.x = state_.lastValidBallField.x + state_.lastValidBallVel.x * leadSec;
        expectedBallNow.y = state_.lastValidBallField.y + state_.lastValidBallVel.y * leadSec;
    }
    const bool rayOccluded =
        hasBallRef &&
        !knownRobots.empty() &&
        (isSegmentOccludedByAnyRobot(
             {gkPose.x, gkPose.y}, expectedBallNow, knownRobots, 0.36, 0.35, 5.50, 0.25) ||
         (state_.hasLastValidBall && !brain_->data->ballDetected &&
          isSegmentOccludedByAnyRobot(
              {gkPose.x, gkPose.y},
              {state_.lastValidBallField.x, state_.lastValidBallField.y},
              knownRobots,
              0.36,
              0.35,
              5.50,
              0.25)));
    state_.sightlineOccluded = rayOccluded;

    state_.currentThreat = currentThreat;
    if (currentThreat) {
        state_.heldThreat = false;
        state_.occludedThreatHold =
            rayOccluded && !brain_->data->ballDetected && std::isfinite(obsAgeSec) && obsAgeSec >= 0.12;
        state_.predictionActiveThreat = true;
        state_.interceptPoint = {pred.interceptX, pred.interceptY};
        state_.timeToInterceptSec = remainingSec;
        state_.interceptTime = now + rclcpp::Duration::from_nanoseconds(
            static_cast<int64_t>(remainingSec * 1e9));
        state_.lastThreatTime = now;

        brain_->data->ballWillBreach = true;
        brain_->data->ballInterceptPoint = state_.interceptPoint;
        brain_->data->ballInterceptTime = state_.interceptTime;
        brain_->data->reliableBallPredict = true;
    } else {
        const double sinceLastThreatMs = safeMsecDiff(now, state_.lastThreatTime);
        // Immediately drop heldThreat if fresh valid observations show the ball deflected
        // away from goal or went clearly wide, instead of remaining frozen on stale target.
        // Ignore transient aerial-to-ground projection spikes (high maneuver prob while airborne)
        // so an airborne parabola never aborts an active BLOCK_SHOT prematurely.
        const bool aerialProjectionSpike =
            (state_.estimatedBallZ > 0.34 || lastBallAerial_) &&
            state_.immManeuverProb > 0.85;
        const bool freshContradictsThreat =
            !aerialProjectionSpike &&
            pred.valid &&
            std::isfinite(obsAgeSec) &&
            obsAgeSec <= 0.18 &&
            (!pred.movingTowardOwnGoal ||
             (pred.reason == "outside_goal" &&
              std::abs(pred.interceptY) > fd.goalWidth / 2.0 + cfg_.predictionGoalMargin + 0.25));
        const double remToInterceptMs = std::max(0.0, -safeMsecDiff(now, state_.interceptTime));
        // When a robot blocks our sightline mid-shot (partially blocked shot), extend
        // activation hold until just past predicted arrival (capped at 1350 ms) so the
        // goalkeeper never abandons the save target right before the ball emerges.
        const bool activeShotOccluded =
            rayOccluded &&
            !brain_->data->ballDetected &&
            remToInterceptMs > 0.0 &&
            remToInterceptMs <= 1600.0;
        const double effectiveHoldMsec = activeShotOccluded
            ? std::min(1350.0, std::max(cfg_.predictionActivationHoldMsec, remToInterceptMs + 180.0))
            : cfg_.predictionActivationHoldMsec;
        const bool withinHold = !state_.ballClearlyBehind &&
                                !freshContradictsThreat &&
                                std::isfinite(sinceLastThreatMs) &&
                                sinceLastThreatMs >= -50.0 &&
                                sinceLastThreatMs <= effectiveHoldMsec;
        if (withinHold) {
            state_.heldThreat = true;
            state_.occludedThreatHold = activeShotOccluded;
            state_.predictionActiveThreat = true;
            const double remHoldSec = std::max(
                0.0, -safeMsecDiff(now, state_.interceptTime) / 1000.0);
            state_.timeToInterceptSec = remHoldSec;
            brain_->data->ballWillBreach = true;
            brain_->data->ballInterceptPoint = state_.interceptPoint;
            brain_->data->ballInterceptTime = state_.interceptTime;
        } else {
            state_.heldThreat = false;
            state_.occludedThreatHold = false;
            state_.predictionActiveThreat = false;
            state_.timeToInterceptSec = std::numeric_limits<double>::infinity();
            brain_->data->ballWillBreach = false;
            clearBlockTargetCache();
        }
    }

    // Teammate-assisted shot prediction: when the goalkeeper has no direct ball sight
    // (e.g. occluded by a robot in front), track direct teammate ball detections in a
    // separate IMM tracker so we can pre-position onto an incoming shot along the block line.
    state_.teamAssistedThreat = false;
    state_.teamPredTimeToBlock = std::numeric_limits<double>::infinity();
    state_.teamPredSpeed = 0.0;
    const bool tmReliableNow = brain_->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (tmReliableNow && tmLastSelectionDirect_) {
        ImmBallTracker tmImmSnap;
        {
            std::lock_guard<std::mutex> lock(obsMutex_);
            if (tmBallImmTracker_.isInitialized() &&
                (now.seconds() - tmBallImmTracker_.lastTimeSec()) > 1.20) {
                tmBallImmTracker_.reset();
            }
            tmImmSnap = tmBallImmTracker_;
        }
        if (tmImmSnap.isInitialized() && tmImmSnap.sampleCount() >= 2) {
            PredictionConfig tmPcfg = pcfg;
            tmPcfg.minSamples = 2;
            tmPcfg.minSpanSec = 0.08;
            tmPcfg.minSpeed = std::max(1.25, cfg_.predictionMinSpeed);
            tmPcfg.minTowardGoalSpeed = std::max(0.90, cfg_.predictionMinTowardGoalSpeed);
            ImmFilterConfig tmImmCfg{};
            tmImmCfg.deceleration = cfg_.predictionDeceleration;
            tmImmCfg.rollAccelNoise = 1.20;
            tmImmCfg.maneuverAccelNoise = 12.0;
            tmImmCfg.measNoiseBase = 0.12;
            tmImmCfg.measNoisePerMeter = 0.025;
            tmImmCfg.maxInterceptStd = 1.80;
            tmImmCfg.resetGapSec = 1.20;
            double tmStdY = 0.0;
            const PredictionResult tmPred = tmImmSnap.predictTrajectory(tmPcfg, tmImmCfg, &tmStdY);
            if (tmPred.fitComputed) {
                state_.tmBallVel = {tmPred.velocityX, tmPred.velocityY};
                state_.teamPredSpeed = tmPred.speed;
            }
            const double tmObsAgeSec = std::max(0.0, now.seconds() - tmImmSnap.lastTimeSec());
            const double tmRemSec = tmPred.threatensGoal
                ? (tmPred.timeToBlock - tmObsAgeSec)
                : std::numeric_limits<double>::infinity();
            if (!brain_->data->ballDetected &&
                tmPred.threatensGoal &&
                tmPred.speed >= 1.35 &&
                std::isfinite(tmRemSec) &&
                tmRemSec >= 0.0 &&
                tmRemSec <= cfg_.predictionMaxTimeToBlock) {
                state_.teamAssistedThreat = true;
                state_.teamPredInterceptY = tmPred.interceptY;
                state_.teamPredTimeToBlock = tmRemSec;
            }
        }
    } else if (!tmReliableNow) {
        state_.tmBallVel = {0.0, 0.0};
    }

    // Clear stale threat history after prolonged ball loss so post_block_clearance is never
    // inherited by an unrelated next play.
    if (!brain_->tree->getEntry<bool>("ball_location_known") &&
        std::isfinite(state_.localBallAgeMsec) &&
        state_.localBallAgeMsec > 1500.0) {
        state_.lastThreatTime = rclcpp::Time(0, 0, now.get_clock_type());
    }

    const double sinceThreatMs = safeMsecDiff(now, state_.lastThreatTime);
    const bool ballSlowAfterBlock =
        !pred.fitComputed || !pred.movingTowardOwnGoal || pred.speed < 0.90;
    state_.postBlockClearance =
        !state_.predictionActiveThreat &&
        ballSlowAfterBlock &&
        std::isfinite(sinceThreatMs) &&
        sinceThreatMs >= -50.0 &&
        sinceThreatMs <= cfg_.predictionPostBlockClaimMsec;

    // Populate BrainData predicted trajectory for Rerun visualization
    brain_->data->predictedBallPos.clear();
    brain_->data->predictedBallPos.reserve(pred.trajectory.size());
    for (const auto &pt : pred.trajectory) {
        brain_->data->predictedBallPos.push_back({pt.x, pt.y});
    }
    brain_->data->ballPosPredictTime = now;
}

bool GoalkeeperManager::selectTeammateBall(const std::vector<TeammateBallCandidate> &candidates,
                                           int aliveTeammateCount,
                                           bool commEnabled)
{
    if (!isV2GoalkeeperActive()) return false;

    const auto now = brain_->monotonicNow();
    state_.aliveTeammateCount = aliveTeammateCount;
    state_.autonomousNoComm = (!commEnabled) || (aliveTeammateCount == 0);

    TeammateBallFilterConfig tcfg{};
    tcfg.selfPose = brain_->data->robotPoseToField;
    tcfg.field = brain_->config->fieldDimensions;
    tcfg.fieldFilterReady = isFieldFilterReady();
    tcfg.rejectOutsideField = cfg_.predictionRejectOutsideField;
    tcfg.rejectBehindOwnGoal = cfg_.perceptionRejectBehindOwnGoal;
    tcfg.fieldMargin = cfg_.predictionFieldMargin;
    tcfg.useLocationKnown = cfg_.teamBallUseLocationKnown;
    tcfg.maxObservationAgeMsec = cfg_.teamBallMaxObservationAgeMsec;
    tcfg.minConfidence = cfg_.teamBallConfidenceThreshold;
    tcfg.localProximityThreshold = cfg_.teamBallDistThreshold;
    tcfg.bypassProximityWhenLocalUnknown = !brain_->tree->getEntry<bool>("ball_location_known");
    tcfg.blindProximityFloor = 0.25;
    tcfg.continuityFilterEnabled = cfg_.predictionContinuityFilterEnabled;
    tcfg.hasPreviousTmBall = hasTmBallHistory_;
    tcfg.previousTmBallField = lastTmBallPos_;
    tcfg.previousTmBallAgeMsec = safeMsecDiff(now, lastTmBallTime_);
    tcfg.maxSampleJump = cfg_.predictionMaxSampleJump;
    tcfg.dynamicJumpFilterEnabled = cfg_.predictionDynamicJumpFilterEnabled;
    tcfg.maxBallSpeed = cfg_.predictionMaxSpeed;
    tcfg.jumpMargin = cfg_.predictionMaxSampleJumpMargin;

    const TeammateBallSelection sel = selectGoalkeeperTeammateBall(candidates, tcfg);

    if (sel.rejectedConfidenceCount > 0) {
        state_.rejections.tmBallConfidenceCount += sel.rejectedConfidenceCount;
        state_.rejections.lastTmBallConfidence = sel.lastRejectedConfidence;
        state_.rejections.lastTmBallConfidencePlayerId = sel.lastRejectedConfidencePlayerId;
    }
    if (sel.rejectedJumpCount > 0) {
        state_.rejections.tmBallJumpCount += sel.rejectedJumpCount;
        state_.rejections.lastTmBallJumpDistance = sel.lastJumpDistance;
        state_.rejections.lastTmBallJumpAllowed = sel.lastJumpAllowed;
        state_.rejections.lastTmBallJumpX = sel.lastRejectedJumpPoint.x;
        state_.rejections.lastTmBallJumpY = sel.lastRejectedJumpPoint.y;
        state_.rejections.lastTmBallJumpPlayerId = sel.lastRejectedJumpPlayerId;
    }

    if (sel.found) {
        brain_->data->tmBall.posToField = sel.ballPosToField;
        brain_->data->tmBall.confidence = sel.confidence;
        brain_->data->tmBall.timePoint = now;
        brain_->updateRelativePos(brain_->data->tmBall);
        brain_->tree->setEntry<bool>("tm_ball_pos_reliable", true);

        lastTmBallPos_ = sel.ballPosToField;
        lastTmBallTime_ = now;
        hasTmBallHistory_ = true;
        tmLastSelectionDirect_ = sel.fromDirectDetection;
        state_.tmBallAgeMsec = sel.observationAgeMsec;
        state_.tmBallProviderId = sel.providerId;

        if (!brain_->tree->getEntry<bool>("ball_location_known")) {
            state_.hasLastValidBall = true;
            state_.lastValidBallField = sel.ballPosToField;
            state_.lastValidBallTime = now;
        }
        if (sel.fromDirectDetection) {
            const double obsSec = now.seconds() - std::clamp(sel.observationAgeMsec, 0.0, 500.0) / 1000.0;
            const double dtTm = (lastTmImmObsSec_ > 0.0) ? (obsSec - lastTmImmObsSec_) : 1.0;
            const double moveTm = std::hypot(
                sel.ballPosToField.x - lastTmImmPos_.x,
                sel.ballPosToField.y - lastTmImmPos_.y);
            // Deduplicate 100 Hz re-evaluations of the same 10 Hz UDP packet so stationary
            // duplicate samples never collapse tmBallImmTracker_ velocity toward zero.
            const bool isNewTmSample =
                (lastTmImmObsSec_ <= 0.0) ||
                (dtTm >= 0.045 && (moveTm >= 0.02 || dtTm >= 0.095));
            if (isNewTmSample) {
                const double rangeToGk = std::hypot(
                    sel.ballPosToField.x - brain_->data->robotPoseToField.x,
                    sel.ballPosToField.y - brain_->data->robotPoseToField.y);
                ImmFilterConfig tmImmCfg{};
                tmImmCfg.deceleration = cfg_.predictionDeceleration;
                tmImmCfg.rollAccelNoise = 1.20;
                tmImmCfg.maneuverAccelNoise = 12.0;
                tmImmCfg.measNoiseBase = 0.12;
                tmImmCfg.measNoisePerMeter = 0.025;
                tmImmCfg.maxInterceptStd = 1.80;
                tmImmCfg.resetGapSec = 1.20;
                std::lock_guard<std::mutex> lock(obsMutex_);
                // Reset collapsed stationary covariance when teammate reports sudden fast shot
                // advancing toward own goal from rest.
                const double towardGoalDx = lastTmImmPos_.x - sel.ballPosToField.x;
                if (lastTmImmObsSec_ > 0.0 &&
                    dtTm > 0.04 && dtTm <= 0.45 &&
                    state_.teamPredSpeed < 0.80 &&
                    towardGoalDx >= 0.22 &&
                    (moveTm / dtTm) >= 2.0) {
                    const double prevRange = std::hypot(
                        lastTmImmPos_.x - brain_->data->robotPoseToField.x,
                        lastTmImmPos_.y - brain_->data->robotPoseToField.y);
                    tmBallImmTracker_.reset();
                    tmBallImmTracker_.update(
                        lastTmImmObsSec_, lastTmImmPos_.x, lastTmImmPos_.y, prevRange, false, tmImmCfg);
                }
                tmBallImmTracker_.update(
                    obsSec, sel.ballPosToField.x, sel.ballPosToField.y, rangeToGk, false, tmImmCfg);
                lastTmImmObsSec_ = obsSec;
                lastTmImmPos_ = sel.ballPosToField;
            }
        }
    } else {
        const double sinceLastMs = safeMsecDiff(now, lastTmBallTime_);
        if (!hasTmBallHistory_ || !std::isfinite(sinceLastMs) ||
            sinceLastMs < -50.0 || sinceLastMs > cfg_.teamBallMaxObservationAgeMsec) {
            brain_->tree->setEntry<bool>("tm_ball_pos_reliable", false);
            state_.tmBallAgeMsec = std::numeric_limits<double>::infinity();
            state_.tmBallProviderId = 0;
            tmLastSelectionDirect_ = false;
            lastTmImmObsSec_ = -1.0;
            std::lock_guard<std::mutex> lock(obsMutex_);
            tmBallImmTracker_.reset();
        }
    }

    const bool localKnown = brain_->tree->getEntry<bool>("ball_location_known");
    const bool tmReliable = brain_->tree->getEntry<bool>("tm_ball_pos_reliable");
    if (!localKnown) {
        if (tmReliable) {
            brain_->data->robotBallAngleToField = std::atan2(
                brain_->data->tmBall.posToField.y - brain_->data->robotPoseToField.y,
                brain_->data->tmBall.posToField.x - brain_->data->robotPoseToField.x);
            brain_->tree->setEntry<double>("ball_range", brain_->data->tmBall.range);
            if (!brain_->data->ballDetected) {
                state_.activeBallSource = "team";
            }
        } else {
            brain_->data->robotBallAngleToField = 0.0;
            brain_->tree->setEntry<double>("ball_range", 0.0);
            if (!brain_->data->ballDetected) {
                state_.activeBallSource = "none";
            }
        }
    }
    return true;
}

void GoalkeeperManager::onDecisionUpdated(Decision decision,
                                          const std::string &reason,
                                          const rclcpp::Time &inputStamp)
{
    const std::string decStr = decisionToString(decision);
    const auto now = brain_->monotonicNow();
    const bool changed = (decStr != state_.decision);

    state_.decision = decStr;
    state_.decisionReason = reason;

    if (changed) {
        auto &rx = state_.reaction;
        rx.trackedDecision = decStr;
        rx.decisionChangedAt = now;
        rx.decisionInputStamp = inputStamp;
        rx.hasFirstCommand = false;
        rx.hasMotion = false;
        rx.hasAlignedMotion = false;
        rx.startOdomPose = brain_->data->robotPoseToOdom;
        rx.startOdomValid = true;
        rx.detectionToDecisionMsec = safeMsecDiff(now, inputStamp);
        rx.decisionToCommandMsec = -1.0;
        rx.commandToMotionMsec = -1.0;
        rx.decisionToMotionMsec = -1.0;
        rx.commandToAlignedMotionMsec = -1.0;
        rx.decisionToAlignedMotionMsec = -1.0;
        rx.pending = (decision == Decision::BlockShot || decision == Decision::Chase ||
                      decision == Decision::Adjust || decision == Decision::Kick ||
                      decision == Decision::Retreat);
        rx.stage = rx.pending ? "waiting_command" : "idle";
    }
}

void GoalkeeperManager::updateReactionDiagnostics()
{
    auto &rx = state_.reaction;
    if (!rx.pending || !rx.hasFirstCommand || !rx.startOdomValid) return;

    const auto now = brain_->monotonicNow();
    const auto &cur = brain_->data->robotPoseToOdom;
    const double dx = cur.x - rx.startOdomPose.x;
    const double dy = cur.y - rx.startOdomPose.y;
    const double disp = std::hypot(dx, dy);
    const double dtheta = std::abs(toPInPI(cur.theta - rx.startOdomPose.theta));

    constexpr double kDispThresholdM = 0.015;
    constexpr double kRotThresholdRad = 0.02;

    if (!rx.hasMotion && (disp >= kDispThresholdM || dtheta >= kRotThresholdRad)) {
        rx.hasMotion = true;
        rx.motionDetectedAt = now;
        rx.commandToMotionMsec = safeMsecDiff(now, rx.firstCommandAt);
        rx.decisionToMotionMsec = safeMsecDiff(now, rx.decisionChangedAt);
        rx.stage = "moving";
    }

    if (rx.hasMotion && !rx.hasAlignedMotion) {
        const double c = std::cos(rx.startOdomPose.theta);
        const double s = std::sin(rx.startOdomPose.theta);
        const double rxDisp = c * dx + s * dy;
        const double ryDisp = -s * dx + c * dy;
        const double dot = rxDisp * rx.firstNonZeroCmd.vx + ryDisp * rx.firstNonZeroCmd.vy;
        const double rotMatch = toPInPI(cur.theta - rx.startOdomPose.theta) * rx.firstNonZeroCmd.vtheta;
        if (dot > 0.005 || rotMatch > 0.005) {
            rx.hasAlignedMotion = true;
            rx.alignedMotionDetectedAt = now;
            rx.commandToAlignedMotionMsec = safeMsecDiff(now, rx.firstCommandAt);
            rx.decisionToAlignedMotionMsec = safeMsecDiff(now, rx.decisionChangedAt);
            rx.pending = false;
        }
    }
}

void GoalkeeperManager::clearBlockTargetCache()
{
    state_.blockTarget.active = false;
    state_.blockTarget.forwardInterceptActive = false;
    state_.blockTarget.frontIntercept = false;
    state_.blockTarget.urgentBlock = false;
    state_.blockTarget.targetSource = "none";
    state_.blockTarget.hasCachedTarget = false;
    state_.blockTarget.shinOffsetSign = 0.0;
}

void GoalkeeperManager::onSimClockReset(const rclcpp::Time &now)
{
    const rclcpp::Time zeroTime(0, 0, now.get_clock_type());
    {
        std::lock_guard<std::mutex> lock(obsMutex_);
        observations_.clear();
        immTracker_.reset();
        tmBallImmTracker_.reset();
    }
    tmLastSelectionDirect_ = false;
    consecutiveBehindFrames_ = 0;
    lastBallAerial_ = false;
    lastBallEstimatedZ_ = 0.5 * std::max(0.10, cfg_.perceptionBallDiameterM);
    state_.recentObservations.clear();
    state_.lastPrediction = {};
    state_.currentThreat = false;
    state_.heldThreat = false;
    state_.predictionActiveThreat = false;
    state_.sightlineOccluded = false;
    state_.occludedThreatHold = false;
    state_.sightlinePeekActive = false;
    state_.teamAssistedThreat = false;
    state_.teamPredInterceptY = 0.0;
    state_.teamPredTimeToBlock = std::numeric_limits<double>::infinity();
    state_.teamPredSpeed = 0.0;
    state_.tmBallVel = {0.0, 0.0};
    state_.hasLastValidBall = false;
    state_.lastValidBallField = {0.0, 0.0, 0.0};
    state_.lastValidBallVel = {0.0, 0.0};
    state_.lastValidBallTime = zeroTime;
    state_.postBlockClearance = false;
    state_.timeToInterceptSec = std::numeric_limits<double>::infinity();
    state_.lastThreatTime = zeroTime;
    state_.interceptTime = zeroTime;
    state_.rawBall = {};
    state_.rawBall.timePoint = zeroTime;
    state_.ballClearlyBehind = false;
    state_.hasOdomSample = false;
    state_.lastOdomSampleTime = zeroTime;
    state_.measuredOdomVel = {};
    state_.measuredOdomSpeed = 0.0;
    state_.aliveTeammateCount = 0;
    state_.autonomousNoComm = true;
    state_.reaction = {};
    state_.hasHeadCmd = false;
    state_.lastHeadCmdTime = zeroTime;
    state_.scanActive = false;
    state_.lastScanTickTime = zeroTime;
    hasTmBallHistory_ = false;
    lastTmBallTime_ = zeroTime;
    lastTelemetryPubTime_ = zeroTime;
    clearBlockTargetCache();
}

void GoalkeeperManager::publishTelemetryIfDue()
{
    if (!cfg_.telemetryEnabled || !pubStatus_ || !pubDecision_) return;

    const auto now = brain_->monotonicNow();
    const double periodMs = 1000.0 / std::max(1.0, cfg_.telemetryRateHz);
    const double sinceLast = safeMsecDiff(now, lastTelemetryPubTime_);
    if (lastTelemetryPubTime_.nanoseconds() > 0 && std::isfinite(sinceLast) &&
        sinceLast >= 0.0 && sinceLast < periodMs) {
        return;
    }
    lastTelemetryPubTime_ = now;

    // Publish decision string
    std_msgs::msg::String decMsg;
    decMsg.data = isV2GoalkeeperActive()
        ? state_.decision
        : brain_->tree->getEntry<std::string>("goalie_mode");
    pubDecision_->publish(decMsg);

    const auto &fd = brain_->config->fieldDimensions;
    const auto &robot = brain_->data->robotPoseToField;
    const auto &ball = brain_->data->ball;
    const auto &tmBall = brain_->data->tmBall;
    const auto &pred = state_.lastPrediction;
    const auto &rx = state_.reaction;
    const auto &bt = state_.blockTarget;

    nlohmann::json j;
    // Public telemetry timestamp stays on the node's ROS/sim clock (aligned with
    // Rerun "time" and /clock in simulation), while internal timers/ages use monotonicNow().
    j["timestamp_sec"] = brain_->get_clock()->now().seconds();
    j["monotonic_sec"] = now.seconds();
    j["player_id"] = brain_->config->playerId;
    j["team_id"] = brain_->config->teamId;
    j["player_role"] = brain_->tree->getEntry<std::string>("player_role");
    j["engine"] = cfg_.engine;
    j["goalkeeper_mode"] = cfg_.mode;
    j["game_state"] = brain_->tree->getEntry<std::string>("gc_game_state");
    j["game_sub_state"] = brain_->tree->getEntry<std::string>("gc_game_sub_state");
    j["own_score"] = brain_->data->score;
    j["opponent_score"] = brain_->data->oppoScore;

    // Robot pose & localization
    j["robot_x"] = robot.x;
    j["robot_y"] = robot.y;
    j["robot_theta"] = robot.theta;
    j["odom_calibrated"] = brain_->tree->getEntry<bool>("odom_calibrated");
    j["use_mujoco_localization"] = brain_->config->useMujocoLocalization;
    j["localization_ready"] = isFieldFilterReady();
    j["localization_age_msec"] = jsonSafeDouble(safeMsecDiff(now, brain_->data->lastSuccessfulLocalizeTime));

    // Decision & kick / skills
    j["decision"] = decMsg.data;
    j["decision_reason"] = state_.decisionReason;
    j["decision_age_msec"] = jsonSafeDouble(safeMsecDiff(now, rx.decisionChangedAt));
    j["perception_state"] = state_.perceptionState;
    j["active_ball_source"] = state_.activeBallSource;
    j["camera_mode"] = state_.cameraMode;
    j["requested_kick_type"] = state_.requestedKickType;
    j["kick_type"] = state_.effectiveKickType;
    j["skill_visual_kick_available"] = state_.skills.visualKickAvailable;
    j["skill_visual_kick_reason"] = state_.skills.visualKickStatusReason;
    j["skill_visual_kick_refused_count"] = state_.skills.visualKickRefusedCount;
    j["skill_get_up_available"] = state_.skills.getUpAvailable;
    j["skill_get_up_reason"] = state_.skills.getUpStatusReason;
    j["skill_get_up_refused_count"] = state_.skills.getUpRefusedCount;

    // Ball perception
    j["ball_detected"] = brain_->data->ballDetected;
    j["ball_location_known"] = brain_->tree->getEntry<bool>("ball_location_known");
    j["team_ball_reliable"] = brain_->tree->getEntry<bool>("tm_ball_pos_reliable");
    j["ball_out"] = brain_->tree->getEntry<bool>("ball_out");
    j["ball_x"] = ball.posToField.x;
    j["ball_y"] = ball.posToField.y;
    j["ball_robot_x"] = ball.posToRobot.x;
    j["ball_robot_y"] = ball.posToRobot.y;
    j["ball_range"] = jsonSafeDouble(ball.range);
    j["ball_confidence"] = ball.confidence;
    j["local_ball_age_msec"] = jsonSafeDouble(state_.localBallAgeMsec);
    j["team_ball_age_msec"] = jsonSafeDouble(state_.tmBallAgeMsec);
    j["team_ball_provider_id"] = state_.tmBallProviderId;
    j["team_ball_x"] = tmBall.posToField.x;
    j["team_ball_y"] = tmBall.posToField.y;
    j["team_ball_robot_x"] = tmBall.posToRobot.x;
    j["team_ball_robot_y"] = tmBall.posToRobot.y;

    j["recent_direct_observation"] = state_.recentDirectObservation;
    j["recent_close_ball_loss"] = state_.recentCloseBallLoss;
    j["recent_behind_ball"] = state_.recentBehindBall;
    j["ball_clearly_behind"] = state_.ballClearlyBehind;
    j["raw_ball_currently_seen"] = state_.rawBall.currentlySeen;
    j["raw_ball_age_msec"] = jsonSafeDouble(safeMsecDiff(now, state_.rawBall.timePoint));
    j["raw_ball_behind"] = state_.rawBall.behind;
    j["raw_ball_range"] = jsonSafeDouble(state_.rawBall.range);
    j["raw_ball_robot_x"] = state_.rawBall.robotX;
    j["raw_ball_robot_y"] = state_.rawBall.robotY;

    // Rejections
    j["rejected_outside_field_count"] = state_.rejections.outsideFieldCount;
    j["rejected_behind_own_goal_count"] = state_.rejections.behindOwnGoalCount;
    j["rejected_behind_ball_count"] = state_.rejections.behindBallCount;
    j["rejected_local_jump_count"] = state_.rejections.localJumpCount;
    j["rejected_tm_ball_jump_count"] = state_.rejections.tmBallJumpCount;
    j["rejected_tm_ball_confidence_count"] = state_.rejections.tmBallConfidenceCount;

    // Prediction & interception
    j["prediction_enabled"] = cfg_.predictionEnabled;
    j["prediction_filter_mode"] = state_.predictionFilterMode;
    j["imm_maneuver_prob"] = state_.immManeuverProb;
    j["intercept_y_std"] = jsonSafeDouble(state_.interceptYStd);
    j["aerial_ball_detected"] = state_.aerialBallDetected;
    j["estimated_ball_z"] = jsonSafeDouble(state_.estimatedBallZ);
    j["aerial_correction_count"] = state_.aerialCorrectionCount;
    j["prediction_fit_computed"] = pred.fitComputed;
    j["prediction_valid"] = pred.valid;
    j["prediction_reason"] = pred.reason;
    j["threatens_goal"] = state_.predictionActiveThreat;
    j["prediction_current_threat"] = state_.currentThreat;
    j["prediction_held_threat"] = state_.heldThreat;
    j["sightline_occluded"] = state_.sightlineOccluded;
    j["occluded_threat_hold"] = state_.occludedThreatHold;
    j["sightline_peek_active"] = state_.sightlinePeekActive;
    j["team_assisted_threat"] = state_.teamAssistedThreat;
    j["team_pred_intercept_y"] = state_.teamPredInterceptY;
    j["team_pred_speed"] = state_.teamPredSpeed;
    j["velocity_x"] = pred.velocityX;
    j["velocity_y"] = pred.velocityY;
    j["speed"] = pred.speed;
    j["r_squared"] = pred.rSquared;
    j["r_squared_x"] = pred.rSquaredX;
    j["r_squared_y"] = pred.rSquaredY;
    j["residual"] = jsonSafeDouble(pred.residualRms);
    j["sample_count"] = state_.recentObservations.size();
    j["sample_span_msec"] = pred.sampleSpanSec * 1000.0;
    j["observation_age_msec"] = jsonSafeDouble(state_.lastObservationAgeMsec);
    j["sample_jump"] = state_.lastSampleJump;
    j["allowed_sample_jump"] = state_.lastAllowedSampleJump;
    j["intercept_x"] = state_.interceptPoint.x;
    j["intercept_y"] = state_.interceptPoint.y;
    j["time_to_intercept"] = jsonSafeDouble(state_.timeToInterceptSec);
    j["block_line_x"] = state_.blockLineX;
    j["forward_intercept_enabled"] = cfg_.interceptEnabled;
    j["forward_intercept_active"] = bt.forwardInterceptActive;
    j["front_intercept"] = bt.frontIntercept;
    j["urgent_block"] = bt.urgentBlock;
    j["block_target_source"] = bt.targetSource;
    j["adaptive_reach_speed"] = bt.adaptiveReachSpeed;
    j["block_target_field_x"] = bt.targetFieldX;
    j["block_target_field_y"] = bt.targetFieldY;
    j["block_target_robot_x"] = bt.targetRobotX;
    j["block_target_robot_y"] = bt.targetRobotY;
    j["block_target_time"] = jsonSafeDouble(bt.targetTimeSec);
    j["post_block_clearance"] = state_.postBlockClearance;

    nlohmann::json obsArr = nlohmann::json::array();
    for (const auto &o : state_.recentObservations) {
        obsArr.push_back({o.x, o.y});
    }
    j["observations"] = obsArr;
    nlohmann::json trajArr = nlohmann::json::array();
    for (const auto &t : pred.trajectory) {
        trajArr.push_back({t.x, t.y});
    }
    j["trajectory"] = trajArr;

    // Commands & measured velocities
    j["command_requested_x"] = state_.requestedCmd.vx;
    j["command_requested_y"] = state_.requestedCmd.vy;
    j["command_requested_theta"] = state_.requestedCmd.vtheta;
    j["command_sent_x"] = state_.sentCmd.vx;
    j["command_sent_y"] = state_.sentCmd.vy;
    j["command_sent_theta"] = state_.sentCmd.vtheta;
    j["command_age_msec"] = jsonSafeDouble(safeMsecDiff(now, state_.lastCmdTime));
    j["odom_velocity_x"] = state_.measuredOdomVel.vx;
    j["odom_velocity_y"] = state_.measuredOdomVel.vy;
    j["odom_velocity_theta"] = state_.measuredOdomVel.vtheta;
    j["odom_speed"] = state_.measuredOdomSpeed;

    // Latency pipeline
    j["estimated_detection_latency_msec"] = jsonSafeDouble(state_.estimatedDetectionLatencyMsec);
    j["reaction_stage"] = rx.stage;
    j["reaction_pending"] = rx.pending;
    j["detection_to_decision_msec"] = jsonSafeDouble(rx.detectionToDecisionMsec);
    j["decision_to_command_msec"] = jsonSafeDouble(rx.decisionToCommandMsec);
    j["command_to_motion_msec"] = jsonSafeDouble(rx.commandToMotionMsec);
    j["decision_to_motion_msec"] = jsonSafeDouble(rx.decisionToMotionMsec);
    j["command_to_aligned_motion_msec"] = jsonSafeDouble(rx.commandToAlignedMotionMsec);
    j["decision_to_aligned_motion_msec"] = jsonSafeDouble(rx.decisionToAlignedMotionMsec);

    // Cooperation & teammate communication
    j["team_communication_active"] = brain_->config->enableCom;
    j["autonomous_no_comm"] = state_.autonomousNoComm;
    j["alive_teammate_count"] = state_.aliveTeammateCount;
    j["goalkeeper_may_claim"] = state_.mayClaimBall;
    j["team_lead"] = brain_->data->tmImLead;
    j["claim_cost"] = brain_->data->tmMyCost;
    j["claim_max_cost"] = cfg_.claimMaxCost;
    j["claim_max_ball_range"] = cfg_.claimMaxBallRange;

    nlohmann::json tmArr = nlohmann::json::array();
    const int numPlayers = std::clamp(brain_->config->numOfPlayers, 1, HL_MAX_NUM_PLAYERS);
    const auto tmSnap = brain_->data->snapshotTeamStatuses();
    for (int i = 0; i < numPlayers; ++i) {
        if (i == brain_->config->playerId - 1) continue;
        const auto &tm = tmSnap[i];
        tmArr.push_back({
            {"player_id", i + 1},
            {"role", tm.role},
            {"alive", tm.isAlive},
            {"lead", tm.isLead},
            {"cost", jsonSafeDouble(tm.cost)},
            {"ball_detected", tm.ballDetected},
            {"ball_location_known", tm.ballLocationKnown},
            {"ball_confidence", tm.ballConfidence},
            {"ball_x", tm.ballPosToField.x},
            {"ball_y", tm.ballPosToField.y},
            {"pose_x", tm.robotPoseToField.x},
            {"pose_y", tm.robotPoseToField.y},
            {"pose_theta", tm.robotPoseToField.theta},
            {"comm_age_msec", jsonSafeDouble(safeMsecDiff(now, tm.timeLastCom))},
        });
    }
    j["teammates"] = tmArr;

    // Field geometry
    j["field_length"] = fd.length;
    j["field_width"] = fd.width;
    j["goal_width"] = fd.goalWidth;

    std_msgs::msg::String statusMsg;
    statusMsg.data = j.dump();
    pubStatus_->publish(statusMsg);
}

} // namespace goalkeeper
