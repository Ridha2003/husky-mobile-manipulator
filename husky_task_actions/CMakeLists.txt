cmake_minimum_required(VERSION 3.0.2)
project(husky_task_actions)

find_package(catkin REQUIRED COMPONENTS actionlib_msgs message_generation)

add_action_files(
  DIRECTORY action
  FILES
    TuckArm.action
    NavigateToTable.action
    DockAtTable.action
    ReachAndGraspItem.action
    RetreatAndReturn.action
    PlaceItemGently.action
    FetchItemTask.action
)

generate_messages(
  DEPENDENCIES actionlib_msgs
)

catkin_package(
  CATKIN_DEPENDS actionlib_msgs message_runtime
)
