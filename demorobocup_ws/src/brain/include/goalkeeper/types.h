#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "goalkeeper/decision.h"
#include "goalkeeper/prediction.h"
#include "../types.h"

namespace goalkeeper {

struct VelocityCommand {
    double vx = 0.0;
    double vy = 0.0;
    double vtheta = 0.0;
};

struct SkillAvailability {
    bool visualKickAvailable = true;
    bool visualKickRefusedSeen = false;
    uint64_t visualKickRefusedCount = 0;
    int lastVisualKickStatus = 0;
    std::string visualKickStatusReason = "assumed_available";

    bool getUpAvailable = false;
    bool getUpRefusedSeen = false;
    uint64_t getUpRefusedCount = 0;
    int lastGetUpStatus = 0;
    std::string getUpStatusReason = "unavailable_in_sim";
};

struct RawBallDiagnostics {
    bool currentlySeen = false;
    bool behind = false;
    double range = std::numeric_limits<double>::infinity();
    double yaw = 0.0;
    double robotX = 0.0;
    double robotY = 0.0;
    double confidence = 0.0;
    rclcpp::Time timePoint{0, 0, RCL_ROS_TIME};
};

struct RejectionDiagnostics {
    uint64_t outsideFieldCount = 0;
    double lastOutsideFieldX = 0.0;
    double lastOutsideFieldY = 0.0;
    double lastOutsideFieldConfidence = 0.0;

    uint64_t behindOwnGoalCount = 0;

    uint64_t behindBallCount = 0;
    double lastBehindBallRange = 0.0;
    double lastBehindBallRobotX = 0.0;
    double lastBehindBallRobotY = 0.0;
    double lastBehindBallConfidence = 0.0;

    uint64_t localJumpCount = 0;
    double lastLocalJumpDistance = 0.0;
    double lastLocalJumpAllowed = 0.0;
    double lastLocalJumpX = 0.0;
    double lastLocalJumpY = 0.0;

    uint64_t tmBallJumpCount = 0;
    double lastTmBallJumpDistance = 0.0;
    double lastTmBallJumpAllowed = 0.0;
    double lastTmBallJumpX = 0.0;
    double lastTmBallJumpY = 0.0;
    int lastTmBallJumpPlayerId = 0;

    uint64_t tmBallConfidenceCount = 0;
    double lastTmBallConfidence = 0.0;
    int lastTmBallConfidencePlayerId = 0;
};

struct ReactionDiagnostics {
    std::string stage = "idle";
    bool pending = false;
    std::string trackedDecision = "find";
    rclcpp::Time decisionChangedAt{0, 0, RCL_ROS_TIME};
    rclcpp::Time decisionInputStamp{0, 0, RCL_ROS_TIME};
    rclcpp::Time firstCommandAt{0, 0, RCL_ROS_TIME};
    rclcpp::Time motionDetectedAt{0, 0, RCL_ROS_TIME};
    rclcpp::Time alignedMotionDetectedAt{0, 0, RCL_ROS_TIME};
    Pose2D startOdomPose{};
    bool startOdomValid = false;
    VelocityCommand firstNonZeroCmd{};
    bool hasFirstCommand = false;
    bool hasMotion = false;
    bool hasAlignedMotion = false;

    double detectionToDecisionMsec = -1.0;
    double decisionToCommandMsec = -1.0;
    double commandToMotionMsec = -1.0;
    double decisionToMotionMsec = -1.0;
    double commandToAlignedMotionMsec = -1.0;
    double decisionToAlignedMotionMsec = -1.0;
};

struct BlockTargetState {
    bool active = false;
    bool forwardInterceptActive = false;
    bool frontIntercept = false;
    bool urgentBlock = false;
    std::string targetSource = "none";
    double adaptiveReachSpeed = 0.0;
    double targetFieldX = 0.0;
    double targetFieldY = 0.0;
    double targetRobotX = 0.0;
    double targetRobotY = 0.0;
    double targetTimeSec = std::numeric_limits<double>::infinity();
    rclcpp::Time cachedDeadline{0, 0, RCL_ROS_TIME};
    bool hasCachedTarget = false;
    double shinOffsetSign = 0.0;
};

struct RuntimeState {
    std::string engine = "legacy";
    std::string decision = "find";
    std::string decisionReason = "ball_unknown";
    std::string perceptionState = "searching";
    std::string activeBallSource = "none";
    std::string cameraMode = "scan";
    std::string requestedKickType = "default";
    std::string effectiveKickType = "default";

    bool recentDirectObservation = false;
    bool recentCloseBallLoss = false;
    bool recentBehindBall = false;
    bool ballClearlyBehind = false;
    bool mayClaimBall = false;
    bool postBlockClearance = false;
    bool autonomousNoComm = false;
    int aliveTeammateCount = 0;

    double localBallAgeMsec = std::numeric_limits<double>::infinity();
    double tmBallAgeMsec = std::numeric_limits<double>::infinity();
    int tmBallProviderId = 0;

    // Prediction state
    PredictionResult lastPrediction{};
    std::string predictionFilterMode = "imm_ekf";
    double immManeuverProb = 0.0;
    double interceptYStd = 0.0;
    bool aerialBallDetected = false;
    double estimatedBallZ = 0.11;
    uint64_t aerialCorrectionCount = 0;
    bool currentThreat = false;
    bool heldThreat = false;
    bool predictionActiveThreat = false;
    bool sightlineOccluded = false;
    bool occludedThreatHold = false;
    bool sightlinePeekActive = false;
    bool teamAssistedThreat = false;
    double teamPredInterceptY = 0.0;
    double teamPredTimeToBlock = std::numeric_limits<double>::infinity();
    double teamPredSpeed = 0.0;
    Point2D tmBallVel{0.0, 0.0};
    bool hasLastValidBall = false;
    Point lastValidBallField{0.0, 0.0, 0.0};
    Point2D lastValidBallVel{0.0, 0.0};
    rclcpp::Time lastValidBallTime{0, 0, RCL_ROS_TIME};
    double lastSampleJump = 0.0;
    double lastAllowedSampleJump = 0.0;
    double lastObservationAgeMsec = std::numeric_limits<double>::infinity();
    double estimatedDetectionLatencyMsec = -1.0;
    double blockLineX = 0.0;
    double timeToInterceptSec = std::numeric_limits<double>::infinity();
    Point2D interceptPoint{0.0, 0.0};
    rclcpp::Time interceptTime{0, 0, RCL_ROS_TIME};
    rclcpp::Time lastThreatTime{0, 0, RCL_ROS_TIME};
    std::vector<Observation> recentObservations;

    // Odometry-measured velocity (low-pass filtered, robot frame)
    VelocityCommand measuredOdomVel{};
    double measuredOdomSpeed = 0.0;
    Pose2D lastOdomSample{};
    rclcpp::Time lastOdomSampleTime{0, 0, RCL_ROS_TIME};
    bool hasOdomSample = false;

    // Command telemetry
    VelocityCommand requestedCmd{};
    VelocityCommand sentCmd{};
    rclcpp::Time lastCmdTime{0, 0, RCL_ROS_TIME};

    // Camera tracking/scan continuity
    double lastHeadCmdPitch = 0.35;
    double lastHeadCmdYaw = 0.0;
    double lastSeenBallNormY = 0.5;
    double lastSeenHeadPitch = std::numeric_limits<double>::quiet_NaN();
    rclcpp::Time lastHeadCmdTime{0, 0, RCL_ROS_TIME};
    bool hasHeadCmd = false;
    bool trackingCentered = false;
    double scanPhase = 0.0;
    bool scanActive = false;
    rclcpp::Time lastScanTickTime{0, 0, RCL_ROS_TIME};

    // Sub-states
    RawBallDiagnostics rawBall{};
    RejectionDiagnostics rejections{};
    ReactionDiagnostics reaction{};
    BlockTargetState blockTarget{};
    SkillAvailability skills{};
};

} // namespace goalkeeper
