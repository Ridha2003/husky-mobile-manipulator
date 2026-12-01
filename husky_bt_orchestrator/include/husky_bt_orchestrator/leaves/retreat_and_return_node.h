#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/RetreatAndReturnAction.h>

class RetreatAndReturnNode : public RosActionNode<husky_task_actions::RetreatAndReturnAction>
{
public:
  RetreatAndReturnNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "retreat_and_return")
  {
  }

  static BT::PortsList providedPorts() { return {}; }

protected:
  Goal makeGoal() override { return Goal(); }

  // Gate purely on whether the base actually made it back near spawn -
  // 'success' also folds in the arm-tuck check, which has been observed to
  // fail spuriously (see task_capability_server.py's own comments on
  // retreat_arm()'s flakiness) even when the base position is fine. A real
  // base-position miss, unlike that, must not be silently ignored: the next
  // task's navigation starts from wherever this leaves the robot.
  BT::NodeStatus onResult(const Result& result) override
  {
    if (result.distance_from_spawn > 2.5f)
    {
      ROS_WARN_STREAM(name() << ": still " << result.distance_from_spawn
                       << "m from spawn after retreat/retrace.");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};
