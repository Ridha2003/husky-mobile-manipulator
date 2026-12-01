#pragma once
#include <husky_bt_orchestrator/ros_action_node.h>
#include <husky_task_actions/PlaceItemGentlyAction.h>

class PlaceItemGentlyNode : public RosActionNode<husky_task_actions::PlaceItemGentlyAction>
{
public:
  PlaceItemGentlyNode(const std::string& name, const BT::NodeConfig& config, ros::NodeHandle& nh)
    : RosActionNode(name, config, nh, "place_item_gently")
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
