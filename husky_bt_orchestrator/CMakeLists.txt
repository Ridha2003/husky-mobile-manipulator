cmake_minimum_required(VERSION 3.0.2)
project(husky_bt_orchestrator)

# behaviortree_cpp v4 uses if-constexpr and other C++17 features internally
# (e.g. in utils/safe_any.hpp's type-casting helpers) - without this, those
# templates get fully instantiated on every branch instead of short-
# circuited at compile time, producing bogus "invalid static_cast" errors.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS roscpp actionlib husky_task_actions)
find_package(behaviortree_cpp REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp actionlib husky_task_actions
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${behaviortree_cpp_INCLUDE_DIRS}
)

# Phase 0 toolchain-validation node: confirms BT.CPP v4 + Groot2Publisher
# (what Groot2 actually connects to) work in this environment, before any
# real robot-facing behaviour-tree leaves are written.
add_executable(hello_bt_node src/hello_bt_node.cpp)
target_link_libraries(hello_bt_node
  ${catkin_LIBRARIES}
  ${behaviortree_cpp_LIBRARIES}
)

# Phase 2: real orchestrator - its six leaves are thin actionlib clients
# calling into task_capability_server.py.
add_executable(bt_orchestrator_node src/bt_orchestrator_node.cpp)
add_dependencies(bt_orchestrator_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(bt_orchestrator_node
  ${catkin_LIBRARIES}
  ${behaviortree_cpp_LIBRARIES}
)
