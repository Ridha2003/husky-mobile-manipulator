#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/ReachAndGraspItemAction.h>

class ReachAndGraspItemNode : public RosActionNode<husky_task_actions::ReachAndGraspItemAction>
{
public:
  ReachAndGraspItemNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "reach_and_grasp_item")
  {
  }

  static BT::PortsList providedPorts()
  {
    return { BT::InputPort<std::string>("item_id") };
  }

protected:
  Goal makeGoal() override
  {
    Goal goal;
    getInput("item_id", goal.item_id);
    return goal;
  }
};
