# Husky mobile manipulator: UR3 → UR5 migration and behaviour-tree orchestration

**Robotics internship, Enova Robotics (summer 2026).** Ahmed Ridha Melayah
· Academic supervisor: Walid Ben Haj Othman (MedTech) · Institution supervisor: Jasser Zaag

📄 **Full report (79 pages):** [docs/INT102_Report_Husky_UR5.pdf](docs/INT102_Report_Husky_UR5.pdf)

A simulated mobile manipulator, a Clearpath Husky base with a Universal Robots arm and an RH-P12-RN
parallel gripper, that autonomously fetches a requested item from a table and brings it back. Built with
ROS Noetic, Gazebo 11 and MoveIt, then migrated from a UR3 to a UR5, and finally re-orchestrated as a
behaviour tree (BT.CPP v4, monitored live in Groot2) with an operator GUI.

<p align="center">
  <img src="docs/images/ur5-1.png" width="40%" alt="Husky with the UR5 arm docked at a table">
  <img src="docs/images/behaviour-tree-1.png" width="55%" alt="Fetch-item behaviour tree in Groot2">
</p>

## The task

Six autonomous phases, verified end-to-end from clean simulation restarts:

| # | phase | duration (s) |
|---|---|---|
| 1 | Drive across the obstacle field to the table | 35.6 |
| 2 | Precise docking | 27.4 |
| 3 | Reach for the item | 4.9 |
| 4 | Grasp | 1.3 |
| 5 | Retreat and return to the start | 44.0 |
| 6 | Place the item gently | 17.2 |
| | **total** | **130.4** |

## Three phases of work

1. **Build the system (UR3).** Husky + UR3 + gripper in Gazebo, MoveIt planning, navigation goals
   transformed from the world frame to odometry, and a Python task script for the six phases.
2. **Migrate to the UR5** for more reach and payload, and as a test of how portable the architecture
   really was. It was not a drop-in swap: **nine defects across three layers** had to be diagnosed and fixed.
3. **Behaviour-tree orchestration.** The imperative script became a `husky_bt_orchestrator` package in
   BT.CPP, with explicit `Fallback` recovery branches (`DockOrAbort`, `GraspOrRecover`), live monitoring in
   Groot2, a Tkinter operator GUI, and a larger world: three tables and six items (a bottle and a glass in
   red, green and blue) among randomised obstacles.

## The nine defects

Each was handled as a case study: symptom, root cause isolated with minimal reproduction scripts against
MoveIt's IK and state-validity services, fix, and verification from a clean restart.

| layer | defect | root cause in short |
|---|---|---|
| Physics | 1. Robot launched across the map at spawn (~188 m) | arm mount height too low for the UR5's longer links |
| Physics | 2. Objects fall through the table | asset name collided with Gazebo's own model database |
| Planning | 3. Robot flung while retreating after a grasp | grasped object not attached to the planning scene |
| Planning | 4. Legitimate motions blocked | oversized collision safety margin |
| Planning | 5. "Home" pose self-colliding with an object held | held object touches the folded wrist links; fixed via `touch_links` |
| Planning | 6. Arm fails to tuck at task start | race: planning before the `move_group` action server handshake finished |
| Planning | 7. Joint wind-up | blind retries on an unreliable actionlib status flag |
| Orchestration | 8. Doomed reach after a failed dock | no guard on navigation failure |
| Orchestration | 9. Item dropped instead of placed | unreachable "dead zone" in the placement workspace |

**Main lesson:** in a collision-aware simulated robot, no component's self-reported status (planning
success flags, actionlib results) can be trusted alone. Only ground-truth state (joint values, object
poses, logged contact pairs) tells a real fix from a test that passed by chance.

## Gallery

<p align="center">
  <img src="docs/images/result-1.png" width="48%" alt="big_room world with three tables and obstacles">
  <img src="docs/images/gui-2.png" width="48%" alt="Operator GUI">
</p>
<p align="center">
  <img src="docs/images/rviz-1.png" width="48%" alt="RViz during navigation">
  <img src="docs/images/ur3-1.png" width="48%" alt="Early Husky/UR3 platform">
</p>

More screenshots, including the defects as they appeared, are in [`docs/images`](docs/images).

## Code

| package | what it is |
|---|---|
| [`husky_ur3_simulator`](husky_ur3_simulator) | Simulation base (Husky + UR3/UR5 + gripper, Gazebo, MoveIt, navigation) with this project's changes: UR5 fixes, `big_room.world`, item models, [`task_assignment.py`](husky_ur3_simulator/husky_ur3_gripper_moveit_config/scripts/task_assignment.py), the capability server and the Tk GUI |
| [`husky_task_actions`](husky_task_actions) | actionlib definitions for the six task phases |
| [`husky_bt_orchestrator`](husky_bt_orchestrator) | BT.CPP v4 orchestrator node and the [`fetch_item.xml`](husky_bt_orchestrator/trees/fetch_item.xml) tree |

**What is mine vs. the base.** The simulator builds on
[husky_ur_simulator](https://github.com/Sungwwoo/husky_ur_simulator) by SungWoo Yang and TaeHyeon Kim
(Kyung Hee University, MIT license). The repository history keeps the two apart: one commit imports the
original unmodified, and the next commit holds all of this project's changes
([see the diff](https://github.com/Ridha2003/husky-mobile-manipulator/commit/d30034b)).

**Run it** (ROS Noetic, Ubuntu 20.04). Clone into `catkin_ws/src` together with
[BehaviorTree.CPP v4](https://github.com/BehaviorTree/BehaviorTree.CPP) and
[gazebo_ros_link_attacher](https://github.com/pal-robotics/gazebo_ros_link_attacher), then:

```bash
catkin_make && source devel/setup.bash
roslaunch husky_bt_orchestrator fetch_demo.launch     # gui:=false to skip the Tk picker
```

## License

MIT, see [`LICENSE`](LICENSE). The simulator base keeps its original MIT license and copyright
([`husky_ur3_simulator/LICENSE`](husky_ur3_simulator/LICENSE)).

## Stack

ROS Noetic · Gazebo 11 · MoveIt · move_base · BT.CPP v4 · Groot2 · Python · C++ · Tkinter · RViz
