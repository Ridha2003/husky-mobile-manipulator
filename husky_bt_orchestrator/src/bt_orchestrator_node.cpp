// Behaviour-tree orchestrator. Hosts the FetchItemTask action: each goal
// writes item_id/table_id to the blackboard and ticks the shared tree until
// it finishes. The six leaves are thin actionlib clients wired to
// task_capability_server.py. One tree + one Groot2Publisher live for the
// whole process, so Groot2 stays attached across successive fetches.
#include <ros/ros.h>
#include <ros/package.h>
#include <actionlib/server/simple_action_server.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>

#include <husky_task_actions/FetchItemTaskAction.h>

#include <husky_bt_orchestrator/leaves/tuck_arm_node.h>
#include <husky_bt_orchestrator/leaves/navigate_to_table_node.h>
#include <husky_bt_orchestrator/leaves/dock_at_table_node.h>
#include <husky_bt_orchestrator/leaves/reach_and_grasp_item_node.h>
#include <husky_bt_orchestrator/leaves/retreat_and_return_node.h>
#include <husky_bt_orchestrator/leaves/place_item_gently_node.h>

#include <map>

using FetchServer = actionlib::SimpleActionServer<husky_task_actions::FetchItemTaskAction>;

static const std::map<std::string, std::string> kItemToTable = {
  { "bottle_red", "table_1" },
  { "glass_red", "table_1" },
  { "bottle_green", "table_2" },
  { "glass_green", "table_2" },
  { "bottle_blue", "table_3" },
  { "glass_blue", "table_3" },
};

class Orchestrator
{
public:
  Orchestrator(ros::NodeHandle& nh)
    : nh_(nh)
    , server_(nh, "fetch_item_task", boost::bind(&Orchestrator::execute, this, _1), false)
  {
    registerLeaves();
    std::string path = ros::package::getPath("husky_bt_orchestrator") + "/trees/fetch_item.xml";
    ROS_INFO_STREAM("bt_orchestrator_node: loading tree from " << path);
    tree_ = factory_.createTreeFromFile(path);
    publisher_ = std::make_unique<BT::Groot2Publisher>(tree_);
    server_.start();
    ROS_INFO("bt_orchestrator_node: Groot2Publisher on port 1667; fetch_item_task action ready.");
  }

private:
  void registerLeaves()
  {
    factory_.registerBuilder<TuckArmNode>("TuckArm",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<TuckArmNode>(n, c, nh_); });
    factory_.registerBuilder<NavigateToTableNode>("NavigateToTable",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<NavigateToTableNode>(n, c, nh_); });
    factory_.registerBuilder<DockAtTableNode>("DockAtTable",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<DockAtTableNode>(n, c, nh_); });
    factory_.registerBuilder<ReachAndGraspItemNode>("ReachAndGraspItem",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<ReachAndGraspItemNode>(n, c, nh_); });
    factory_.registerBuilder<RetreatAndReturnNode>("RetreatAndReturn",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<RetreatAndReturnNode>(n, c, nh_); });
    factory_.registerBuilder<PlaceItemGentlyNode>("PlaceItemGently",
        [this](const std::string& n, const BT::NodeConfig& c) { return std::make_unique<PlaceItemGentlyNode>(n, c, nh_); });
  }

  void execute(const husky_task_actions::FetchItemTaskGoalConstPtr& goal)
  {
    husky_task_actions::FetchItemTaskResult result;

    auto it = kItemToTable.find(goal->item_id);
    if (it == kItemToTable.end())
    {
      result.success = false;
      result.message = "unknown item_id '" + goal->item_id + "'";
      ROS_WARN_STREAM("bt_orchestrator_node: " << result.message);
      server_.setAborted(result, result.message);
      return;
    }

    ROS_INFO_STREAM("bt_orchestrator_node: fetching '" << goal->item_id << "' from " << it->second);
    tree_.haltTree();
    tree_.rootBlackboard()->set("item_id", goal->item_id);
    tree_.rootBlackboard()->set("table_id", it->second);
    tree_.rootBlackboard()->set("current_phase", std::string("starting"));

    std::string last_phase;
    BT::NodeStatus status = BT::NodeStatus::RUNNING;
    ros::Rate rate(10.0);
    while (ros::ok() && status == BT::NodeStatus::RUNNING)
    {
      if (server_.isPreemptRequested())
      {
        tree_.haltTree();
        result.success = false;
        result.message = "cancelled";
        server_.setPreempted(result, result.message);
        return;
      }

      status = tree_.tickOnce();

      std::string phase = tree_.rootBlackboard()->get<std::string>("current_phase");
      if (phase != last_phase)
      {
        last_phase = phase;
        husky_task_actions::FetchItemTaskFeedback fb;
        fb.current_phase = phase;
        server_.publishFeedback(fb);
      }
      rate.sleep();
    }

    result.success = (status == BT::NodeStatus::SUCCESS);
    result.message = result.success ? "delivered" : "task failed during '" + last_phase + "' (see Groot2 / rosout)";
    ROS_INFO_STREAM("bt_orchestrator_node: fetch '" << goal->item_id << "' -> " << result.message);
    if (result.success)
      server_.setSucceeded(result, result.message);
    else
      server_.setAborted(result, result.message);
  }

  ros::NodeHandle& nh_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  std::unique_ptr<BT::Groot2Publisher> publisher_;
  FetchServer server_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "bt_orchestrator_node");
  ros::NodeHandle nh;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  Orchestrator orchestrator(nh);
  ros::waitForShutdown();
  return 0;
}
