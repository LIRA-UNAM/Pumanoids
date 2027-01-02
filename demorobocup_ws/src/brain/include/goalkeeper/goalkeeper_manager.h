#pragma once

#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "booster_msgs/msg/rpc_resp_msg.hpp"

#include "goalkeeper/config.h"
#include "goalkeeper/control.h"
#include "goalkeeper/coordinator.h"
#include "goalkeeper/decision.h"
#include "goalkeeper/perception.h"
#include "goalkeeper/positioning.h"
#include "goalkeeper/prediction.h"
#include "goalkeeper/types.h"

class Brain;

namespace goalkeeper {

class GoalkeeperManager {
public:
    explicit GoalkeeperManager(Brain *brain);

    void declareParameters();
    void init();

    // Reads live ROS parameters so runtime tuning takes effect without recompiling.
    void refreshConfig();

    const GoalkeeperConfig &config() const { return cfg_; }
    const RuntimeState &state() const { return state_; }
    RuntimeState &mutableState() { return state_; }

    bool isV2Engine() const { return cfg_.engine != "legacy"; }
    bool isV2GoalkeeperActive() const;

    // Called on odometer updates (under brainStateMutex_).
    void updateOdomVelocity(const Pose2D &odomPose, const rclcpp::Time &stamp);

    // Called from RobotClient::call and Brain::locoApiResponseCallback to bind PumaSim skill mailbox.
    void recordRpcRequest(const std::string &uuid, int64_t apiId);
    void handleLocoApiResponse(const booster_msgs::msg::RpcRespMsg &msg);
    void updateRecoveryAvailability(bool isAvailable);

    // Called from RobotClient::setVelocity for command & reaction latency telemetry.
    void recordVelocityCommand(const VelocityCommand &requested, const VelocityCommand &sent);

    // Perception, memory, prediction, cooperation hooks.
    bool processBallDetections(const std::vector<GameObject> &ballObjs);
    void recordBallObservation(const GameObject &ball);
    bool updateBallMemory();
    void updatePrediction();
    bool selectTeammateBall(const std::vector<TeammateBallCandidate> &candidates,
                            int aliveTeammateCount,
                            bool commEnabled);

    // Called every Brain::tick() after tree->tick().
    void onDecisionUpdated(Decision decision,
                           const std::string &reason,
                           const rclcpp::Time &inputStamp);
    void updateReactionDiagnostics();
    void publishTelemetryIfDue();
    void onSimClockReset(const rclcpp::Time &now);

    // Shared helpers for BT nodes.
    void clearBlockTargetCache();
    double localBallAgeMsec(const rclcpp::Time &now) const;
    bool isLocalBallFresh(const rclcpp::Time &now) const;
    bool isFieldFilterReady() const;
    std::vector<Point2D> collectBlockingRobotsField() const;

private:
    void expireStaleLocalPerception(const rclcpp::Time &now);

    Brain *brain_;
    GoalkeeperConfig cfg_{};
    RuntimeState state_{};

    mutable std::mutex obsMutex_;
    std::deque<Observation> observations_;
    ImmBallTracker immTracker_{};
    ImmBallTracker tmBallImmTracker_{};
    bool tmLastSelectionDirect_ = false;
    double lastTmImmObsSec_ = -1.0;
    Point lastTmImmPos_{};
    int consecutiveBehindFrames_ = 0;
    bool lastBallAerial_ = false;
    double lastBallEstimatedZ_ = 0.11;

    mutable std::mutex rpcMutex_;
    std::deque<std::pair<std::string, int64_t>> pendingRpcs_;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubDecision_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pubStatus_;
    rclcpp::Subscription<booster_msgs::msg::RpcRespMsg>::SharedPtr subRpcResp_;
    rclcpp::Time lastTelemetryPubTime_{0, 0, RCL_ROS_TIME};
    rclcpp::Time lastTmBallTime_{0, 0, RCL_ROS_TIME};
    bool hasTmBallHistory_ = false;
    Point lastTmBallPos_{};
    bool loggedVisualKickFallback_ = false;
    bool loggedGetUpUnavailable_ = false;
};

} // namespace goalkeeper
