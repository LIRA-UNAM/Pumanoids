#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>

namespace goalkeeper {

struct GoalkeeperConfig {
    // Engine selector: "v2" (modular T2-adapted goalkeeper) | "legacy" (original Pumanoids Analyze2/Intercept2)
    std::string engine = "legacy";
    // Operational mode: "attack" (block + claim + clear) | "guard" (line defense + block only)
    std::string mode = "attack";

    // Robot physical velocity & head bounds (adapted per T1 / K1)
    double robotVxMax = 1.0;
    double robotVxMin = -0.5;
    double robotVyLimit = 0.5;
    double robotVthetaLimit = 1.0;
    double headYawLimitLeft = 1.1;
    double headYawLimitRight = -1.1;
    double headPitchLimitUp = 0.0;
    double headPitchLimitDown = 1.1;

    // Ready positioning
    double readyDistToGoalline = 0.55;
    double readyDistTolerance = 0.30;
    double readyThetaTolerance = 0.15;
    double readyLongRangeThreshold = 1.0;
    double readyTurnThreshold = 0.40;
    double readyVxLimit = 0.70;
    double readyVyLimit = 0.45;
    double readyVthetaLimit = 1.00;
    bool readyAvoidObstacles = false;

    // Bisector blocking positioning
    double blockingDistToGoalline = 0.50;
    double blockingDistTolerance = 0.12;
    double blockingThetaTolerance = 0.25;
    double blockingVxLimit = 0.80;
    double blockingVyLimit = 0.50;
    double blockingVthetaLimit = 1.00;
    double blockingPositionGain = 1.60;
    double blockingOrientationGain = 2.00;
    bool blockingLimitToGoalMouth = true;
    double blockingLateralMargin = 0.20;

    // Chase
    double chaseThreshold = 1.10;
    double chaseVxLimit = 0.85;
    double chaseVyLimit = 0.45;
    double chaseVthetaLimit = 1.00;
    double chaseTargetDistance = 0.35;
    double chaseSafeDistance = 0.55;
    bool chaseDefensiveClampEnabled = true;
    double chaseMaxDepthFromGoalline = 2.80;

    // Adjust
    double adjustTurnThreshold = 0.20;
    double adjustRange = 0.45;
    double adjustVxLimit = 0.60;
    double adjustVyLimit = 0.45;
    double adjustVthetaLimit = 1.00;

    // Claim & cooperation
    double claimMaxBallRange = 2.60;
    double claimMaxCost = 5.0;
    double claimExtraDepth = 0.50;
    double claimLateralMargin = 0.70;
    bool claimRequireTeamLead = true;

    // Camera tracking & search
    double cameraTrackToleranceRatio = 0.22;
    double cameraCenterToleranceFactor = 0.80;
    double cameraFilterTimeConstantSec = 0.08;
    double cameraCommandIntervalSec = 0.03;
    double cameraMaxPitchRate = 0.85;
    double cameraMaxYawRate = 1.25;
    double cameraMinCommandChange = 0.004;
    double cameraSearchCycleMsec = 3200.0;
    double cameraSearchMaxPitchRate = 0.80;
    double cameraSearchMaxYawRate = 1.35;
    bool cameraFrontOnlyEnabled = true;
    double cameraSearchYawLimit = 1.00;
    double cameraTrackingYawLimit = 1.10;
    bool cameraUseTeammateBallHint = true;
    double cameraPitchLimitUp = 0.0;
    double cameraSearchPitchHigh = 0.05;
    double cameraSearchPitchMiddle = 0.40;
    double cameraSearchPitchLow = 0.85;

    // Kick & clearance
    std::string kickType = "default"; // "default" (crab-walk) | "visual" (RLVisionKick with 501 fallback)
    double kickAlignmentTolerance = 0.70;
    double kickDefaultSpeedLimit = 0.90;
    double kickDefaultMinMsec = 900.0;
    bool kickDefaultEnableStabilize = false;
    double kickDefaultStabilizeMsec = 500.0;
    double kickDefaultExitRange = 2.50;
    bool kickDefaultAbortWhenBallMoved = false;
    double kickDefaultBallMoveThreshold = 0.30;
    double kickVisualMinMsec = 1500.0;
    double kickVisualMaxMsec = 5000.0;
    double kickVisualRange = 2.0;
    double kickVisualPreDelayMsec = 50.0;
    double kickVisualPostDelayMsec = 200.0;

    // Teammate ball filtering
    bool teamBallUseLocationKnown = true;
    double teamBallMaxObservationAgeMsec = 500.0;
    double teamBallConfidenceThreshold = 65.0;
    double teamBallDistThreshold = 1.50;

    // Perception recovery & filtering
    bool perceptionFrontBallFilterEnabled = true;
    bool perceptionRejectBehindOwnGoal = true;
    double perceptionLocalBallMaxAgeMsec = 600.0;
    double perceptionCloseBallRange = 0.70;
    double perceptionCloseBallHoldMsec = 350.0;
    double perceptionBehindBallRecoveryRange = 1.20;
    double perceptionBehindBallHoldMsec = 600.0;
    int perceptionBehindBallMinConsecutive = 2;
    bool perceptionMonocularAerialCorrectionEnabled = true;
    double perceptionBallDiameterM = 0.22;
    double perceptionCameraFx = 0.0;
    double perceptionCameraFy = 0.0;

    // Trajectory prediction
    bool predictionEnabled = true;
    std::string predictionFilterType = "imm_ekf"; // "imm_ekf" | "wls"
    bool predictionRequireLocalization = true;
    double predictionHistoryMsec = 600.0;
    int predictionMaxSamples = 20;
    int predictionMinSamples = 3;
    double predictionMinSpanMsec = 60.0;
    double predictionMinSpeed = 0.25;
    double predictionMaxSpeed = 8.0;
    double predictionMinTowardGoalSpeed = 0.30;
    double predictionMinRSquared = 0.80;
    double predictionMaxResidual = 0.25;
    double predictionMaxSampleJump = 0.80;
    bool predictionDynamicJumpFilterEnabled = true;
    double predictionMaxSampleJumpMargin = 0.08;
    bool predictionContinuityFilterEnabled = true;
    double predictionFieldMargin = 0.15;
    bool predictionRejectOutsideField = true;
    double predictionMinBallConfidence = 50.0;
    double predictionRecencyWeight = 2.0;
    double predictionDeceleration = 0.50;
    double predictionImmRollAccelNoise = 0.65;
    double predictionImmManeuverAccelNoise = 12.0;
    double predictionImmMeasNoiseBase = 0.05;
    double predictionImmMeasNoisePerMeter = 0.025;
    double predictionImmMaxInterceptStd = 1.10;
    double predictionStepIntervalMsec = 50.0;
    int predictionStepCount = 60;
    double predictionGoalMargin = 0.15;
    double predictionMinTimeToBlock = 0.08;
    double predictionMaxTimeToBlock = 3.00;
    double predictionActivationHoldMsec = 400.0;
    bool predictionFreezeTargetDuringHold = true;
    double predictionPostBlockClaimMsec = 2500.0;

    // Forward / diagonal interception
    bool interceptEnabled = true;
    double interceptMaxForwardDistance = 0.90;
    double interceptFrontMaxForwardDistance = 1.40;
    double interceptFrontMinForwardDistance = 0.35;
    double interceptFrontLateralThreshold = 0.25;
    double interceptMinBallSeparation = 0.25;
    double interceptSearchStep = 0.05;
    double interceptRobotSpeedMin = 0.30;
    double interceptRobotSpeedMax = 0.85;
    double interceptMeasuredSpeedGain = 1.15;
    double interceptSafetyTimeSec = 0.12;
    double interceptDiagonalVxLimit = 0.85;
    double interceptFrontVxLimit = 1.00;

    // Lateral block controller
    double blockVxLimit = 0.70;
    double blockVyLimit = 0.50;
    double blockVthetaLimit = 1.00;
    double blockPositionGain = 1.90;
    double blockReactionMarginSec = 0.05;
    double blockTargetTolerance = 0.08;
    bool blockApplyMinVelocity = false;
    double blockUrgentTimeSec = 0.60;
    double blockUrgentLateralError = 0.15;
    double blockUrgentVxLimit = 0.40;
    double blockUrgentVyLimit = 0.50;
    double blockUrgentVthetaLimit = 0.0;

    // Telemetry publishing
    bool telemetryEnabled = true;
    double telemetryRateHz = 10.0;

    void clampToSafeRanges() {
        robotVxMax = std::clamp(robotVxMax, 0.1, 3.0);
        robotVxMin = std::clamp(robotVxMin, -2.0, -0.05);
        robotVyLimit = std::clamp(robotVyLimit, 0.1, 2.5);
        robotVthetaLimit = std::clamp(robotVthetaLimit, 0.1, 3.0);

        headYawLimitLeft = std::clamp(headYawLimitLeft, 0.1, 1.57);
        headYawLimitRight = std::clamp(headYawLimitRight, -1.57, -0.1);
        headPitchLimitUp = std::clamp(headPitchLimitUp, -0.35, 0.60);
        headPitchLimitDown = std::clamp(headPitchLimitDown, headPitchLimitUp + 0.1, 1.25);

        cameraPitchLimitUp = std::clamp(cameraPitchLimitUp, headPitchLimitUp, headPitchLimitDown - 0.1);
        cameraSearchPitchHigh = std::clamp(cameraSearchPitchHigh, cameraPitchLimitUp, headPitchLimitDown);
        cameraSearchPitchLow = std::clamp(cameraSearchPitchLow, cameraSearchPitchHigh, headPitchLimitDown);
        cameraSearchPitchMiddle = std::clamp(cameraSearchPitchMiddle, cameraSearchPitchHigh, cameraSearchPitchLow);
        const double maxSymYaw = std::min(headYawLimitLeft, -headYawLimitRight);
        cameraSearchYawLimit = std::clamp(cameraSearchYawLimit, 0.1, maxSymYaw);
        cameraTrackingYawLimit = std::clamp(cameraTrackingYawLimit, 0.1, maxSymYaw);

        predictionMaxSamples = std::clamp(predictionMaxSamples, 3, 100);
        predictionMinSamples = std::clamp(predictionMinSamples, 2, predictionMaxSamples);
        predictionHistoryMsec = std::clamp(predictionHistoryMsec, 150.0, 3000.0);
        predictionMinSpanMsec = std::clamp(predictionMinSpanMsec, 20.0, predictionHistoryMsec);
        predictionMinSpeed = std::clamp(predictionMinSpeed, 0.05, 5.0);
        predictionMaxSpeed = std::clamp(predictionMaxSpeed, predictionMinSpeed + 0.5, 15.0);
        predictionMinRSquared = std::clamp(predictionMinRSquared, 0.0, 0.999);
        predictionMaxResidual = std::clamp(predictionMaxResidual, 0.02, 2.0);
        predictionDeceleration = std::clamp(predictionDeceleration, 0.0, 5.0);
        predictionMinTimeToBlock = std::clamp(predictionMinTimeToBlock, 0.01, 5.0);
        predictionMaxTimeToBlock = std::clamp(predictionMaxTimeToBlock, predictionMinTimeToBlock + 0.05, 10.0);
        predictionImmRollAccelNoise = std::clamp(predictionImmRollAccelNoise, 0.05, 5.0);
        predictionImmManeuverAccelNoise = std::clamp(predictionImmManeuverAccelNoise, predictionImmRollAccelNoise + 0.2, 25.0);
        predictionImmMeasNoiseBase = std::clamp(predictionImmMeasNoiseBase, 0.01, 0.50);
        predictionImmMeasNoisePerMeter = std::clamp(predictionImmMeasNoisePerMeter, 0.0, 0.20);
        predictionImmMaxInterceptStd = std::clamp(predictionImmMaxInterceptStd, 0.15, 3.0);
        perceptionBehindBallMinConsecutive = std::clamp(perceptionBehindBallMinConsecutive, 1, 5);
        perceptionBallDiameterM = std::clamp(perceptionBallDiameterM, 0.12, 0.30);

        interceptRobotSpeedMin = std::clamp(interceptRobotSpeedMin, 0.1, 2.5);
        interceptRobotSpeedMax = std::clamp(interceptRobotSpeedMax, interceptRobotSpeedMin, 3.0);
        interceptSearchStep = std::clamp(interceptSearchStep, 0.02, 0.5);

        telemetryRateHz = std::clamp(telemetryRateHz, 1.0, 30.0);
    }
};

} // namespace goalkeeper
