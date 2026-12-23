#pragma once

#include <behaviortree_cpp/behavior_tree.h>

class Brain;

namespace goalkeeper {

BT::NodeStatus tickBlockingPosition(Brain *brain);
BT::NodeStatus tickCameraTrackBall(Brain *brain);
BT::NodeStatus tickCameraFindBall(Brain *brain);
BT::NodeStatus tickReadyPosition(Brain *brain);

} // namespace goalkeeper
