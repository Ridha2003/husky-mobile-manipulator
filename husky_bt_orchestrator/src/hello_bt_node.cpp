// Phase 0 toolchain-validation node for the planned Husky/UR5 fetch-task
// behaviour-tree orchestrator.
//
// This intentionally does nothing robot-related yet: it just builds a
// trivial two-leaf Sequence tree, attaches BT.CPP v4's Groot2Publisher (the
// mechanism Groot2 actually connects to - NOT the older v3 PublisherZMQ,
// which uses an incompatible legacy wire protocol Groot2 no longer speaks),
// and ticks it in a loop. The goal is purely to confirm, before any real
// leaves are written, that the BT.CPP v4 + Groot2 toolchain actually works
// in this environment (in particular that Groot2 running on Windows can
// reach the Groot2Publisher's TCP port from inside WSL2).
#include <ros/ros.h>
#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>

static const char* kTreeXml = R"(
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <Sequence name="hello_sequence">
      <AlwaysSuccess name="step_1"/>
      <AlwaysSuccess name="step_2"/>
    </Sequence>
  </BehaviorTree>
</root>
)";

int main(int argc, char** argv)
{
  ros::init(argc, argv, "hello_bt_node");
  ros::NodeHandle nh;

  // AlwaysSuccess is already registered by default in BT.CPP's factory.
  BT::BehaviorTreeFactory factory;

  BT::Tree tree = factory.createTreeFromText(kTreeXml);

  // Default server port 1667 - this is what Groot2's "Monitor" mode
  // connects to directly (v4 uses a single port, unlike v3's dual
  // publisher/server port scheme).
  BT::Groot2Publisher publisher(tree);

  ROS_INFO("hello_bt_node: ticking a trivial tree every 1s, Groot2Publisher on port 1667. "
           "Point Groot2's Monitor mode at this WSL2 instance's address to confirm connectivity.");

  ros::Rate rate(1.0);
  while (ros::ok())
  {
    BT::NodeStatus status = tree.tickOnce();
    ROS_INFO_STREAM("tick -> " << BT::toStr(status));
    rate.sleep();
  }

  return 0;
}
