#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/TuckArmAction.h>

class TuckArmNode : public RosActionNode<husky_task_actions::TuckArmAction>
{
public:
  TuckArmNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "tuck_arm")
  {
  }

  static BT::PortsList providedPorts() { return {}; }

protected:
  Goal makeGoal() override { return Goal(); }
};
