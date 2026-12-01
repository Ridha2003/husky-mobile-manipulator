#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/DockAtTableAction.h>

class DockAtTableNode : public RosActionNode<husky_task_actions::DockAtTableAction>
{
public:
  DockAtTableNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "dock_at_table")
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

  // Task-level recovery ("what to do if docking fails") lives in the tree's
  // Fallback branch, not here - this leaf just reports the honest result.
  BT::NodeStatus onResult(const Result& result) override
  {
    if (!result.success)
    {
      ROS_WARN_STREAM(name() << ": dock failed (" << result.failure_reason
                       << "), distance_to_dock=" << result.distance_to_dock);
    }
    return result.success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};
