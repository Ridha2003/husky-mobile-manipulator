#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/NavigateToTableAction.h>

class NavigateToTableNode : public RosActionNode<husky_task_actions::NavigateToTableAction>
{
public:
  NavigateToTableNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "navigate_to_table")
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("table_id") };
  }

protected:
  Goal makeGoal() override
  {
    Goal goal;
    getInput("table_id", goal.table_id);
    return goal;
  }

  // Gate on distance-to-dock rather than move_base's raw success flag: this
  // is only the coarse "get roughly over there" hop - DockAtTable does its
  // own full move_base goal straight to the precise dock point/heading
  // afterward regardless of where this leaves the robot or which way it's
  // facing. Observed failure mode this guards against: the robot reaches
  // the approach point's xy almost exactly, but move_base ABORTs because
  // the mandatory final in-place rotation to face the requested yaw is
  // blocked by a nearby obstacle ("Rotation cmd in collision") - a
  // real-but-irrelevant failure for this leaf's actual purpose.
  BT::NodeStatus onResult(const Result& result) override
  {
    if (result.distance_remaining > 8.0f || result.distance_remaining < 0.0f)
    {
      ROS_WARN_STREAM(name() << ": still " << result.distance_remaining << "m from the table's dock point.");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};
