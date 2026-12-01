#pragma once
// Generic actionlib-client BT.CPP v4 leaf. Wraps any of the six
// husky_task_actions actions (or future ones) as a StatefulActionNode:
// onStart() sends the goal and returns RUNNING immediately (never blocks
// the tick, since these capability-server actions can take 30-90s+),
// onRunning() polls the already-connected client's state without blocking.
// This keeps Groot2's live view responsive even mid-action.
//
// Subclasses only need to implement makeGoal() (built from input ports)
// and, optionally, onResult() if they want to inspect result fields beyond
// the common `bool success`.
#include <behaviortree_cpp/behavior_tree.h>
#include <actionlib/client/simple_action_client.h>
#include <ros/ros.h>

template <typename ActionT>
class RosActionNode : public BT::StatefulActionNode
{
public:
  using Goal = typename ActionT::_action_goal_type::_goal_type;
  using Result = typename ActionT::_action_result_type::_result_type;
  using Client = actionlib::SimpleActionClient<ActionT>;

  RosActionNode(const std::string& name, const BT::NodeConfig& config,
                ros::NodeHandle& nh, const std::string& action_name)
    : BT::StatefulActionNode(name, config)
    , action_name_(action_name)
    , client_(nh, action_name, /*spin_thread=*/true)
  {
    if (!client_.waitForServer(ros::Duration(30.0)))
    {
      ROS_WARN_STREAM(this->name() << ": action server '" << action_name_
                       << "' not available yet after 30s; will still try to "
                          "send the goal when ticked.");
    }
  }

protected:
  virtual Goal makeGoal() = 0;

  virtual BT::NodeStatus onResult(const Result& result)
  {
    return result.success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onStart() override
  {
    config().blackboard->set("current_phase", name());
    client_.sendGoal(makeGoal());
    ROS_INFO_STREAM(name() << ": goal sent to '" << action_name_ << "'.");
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (!client_.getState().isDone())
    {
      return BT::NodeStatus::RUNNING;
    }

    auto state = client_.getState();
    if (state != actionlib::SimpleClientGoalState::SUCCEEDED)
    {
      ROS_WARN_STREAM(name() << ": '" << action_name_
                       << "' did not succeed (state=" << state.toString() << ").");
      return BT::NodeStatus::FAILURE;
    }

    auto result = client_.getResult();
    return onResult(*result);
  }

  void onHalted() override
  {
    client_.cancelGoal();
  }

  std::string action_name_;
  Client client_;
};
