#!/usr/bin/env python3
"""
Actionlib capability server for the big_room fetch task.

This is task_assignment.py refactored so that its six task phases (tuck,
navigate, dock, reach+grasp, retreat+return, place gently) are each exposed
as an independent actionlib action, instead of being called in a single
hardcoded sequence from a stdin-driven run() method. This is what lets the
planned BT.CPP behaviour-tree orchestrator (a separate C++ node acting as an
actionlib *client*) drive the same, unchanged robot logic.

Every helper method below (send_move_base_goal, fine_dock, reach_item,
move_to_relative_pose, retreat_arm/_near_home, attach_item/detach_item,
snap_object_to_gripper, place_item_gently, back_away, retrace_return,
set_gripper) is copied verbatim from task_assignment.py: none of the
hard-won retry/verification behaviour it encodes has been touched. Only the
top-level orchestration (previously TaskRunner.run() and main()'s stdin
loop) has been replaced by action-server plumbing.

Deliberately NOT ported into this server: the task-level recovery decisions
that used to live inside run() ("if docking is still >2m away, abort the
whole task"; "if the grasp fails, retreat and return empty-handed"). Those
are task-orchestration policy, not atomic-capability behaviour, and belong
in whatever is sequencing these actions (a throwaway test client for now,
the BT.CPP orchestrator later) - see the project's internship report,
Section on the BT.CPP architecture decision, for the reasoning.

TABLES/ITEMS below cover the full 3-table / 6-item layout of big_room.world.
"""
import sys
import math

import rospy
import actionlib
from moveit_commander import MoveGroupCommander, roscpp_initialize, PlanningSceneInterface
from geometry_msgs.msg import Pose, PoseStamped, Twist
from std_msgs.msg import Float64
from tf.transformations import quaternion_from_euler, euler_from_quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from moveit_msgs.msg import MoveGroupAction
from gazebo_msgs.msg import ModelStates, ModelState
from gazebo_msgs.srv import SetModelState
from gazebo_ros_link_attacher.srv import Attach, AttachRequest

from husky_task_actions.msg import (
    TuckArmAction, TuckArmResult,
    NavigateToTableAction, NavigateToTableResult,
    DockAtTableAction, DockAtTableResult,
    ReachAndGraspItemAction, ReachAndGraspItemResult,
    RetreatAndReturnAction, RetreatAndReturnResult,
    PlaceItemGentlyAction, PlaceItemGentlyResult,
)

# ---------------------------------------------------------------------------
# World-specific constants (husky_ur3_gazebo/worlds/big_room.world)
# ---------------------------------------------------------------------------
SPAWN_WORLD = (-8.0, -8.0, 0.7854)          # x, y, yaw the robot spawns at

# Per-table navigation/docking constants, for all three tables (see
# big_room.world). dock_world/dock_odom_goal are derived from each table's
# world-frame center+yaw via a rigid transform verified against table_1's
# original hand-tuned values before trusting it for tables 2/3:
#   dock_world  = table_center + R(table_yaw) . (-1.10, 0)   [local -x side]
#   dock_odom   = R(-SPAWN_WORLD_yaw) . (dock_world - SPAWN_WORLD_xy)
#   dock_odom_yaw = table_yaw - SPAWN_WORLD_yaw
# approach_odom_goal is NOT part of that same transform (table_1's (14.0,0.0)
# is an empirically-chosen mid-corridor waypoint, not a clean function of the
# table's own geometry). tables 2/3's approach points are open-floor
# waypoints well clear of every wall (>4m) and every table's exclusion zone,
# rather than points derived from the dock-approach axis - a first attempt
# that pulled the point back along that axis put table_2's approach only
# ~2.4m from the west wall (and table_3's ~0.4m from the east wall), which a
# randomly-placed obstacle could turn into a dead end with no room to route
# around it. Confirmed empirically to be reachable during Phase 4 testing.
TABLES = {
    'table_1': {
        # Standoff point next to the table. Despite the UR5's much longer
        # reach, this rig's *usable* reach margin (once the raised arm mount
        # - see ur5_robot_gripper.urdf.xacro - and the tightened elbow joint
        # limit are accounted for) turned out to be close to the original
        # UR3 distance: pulling the dock back even 0.15m made the grasp
        # consistently unreachable in testing. Keeping the proven distance.
        'dock_world': (1.90, 3.0),
        'dock_world_yaw': 0.0,
        'approach_odom_goal': (14.0, 0.0),
        # precise second goal (odom frame) for the exact dock point/heading,
        # computed from dock_world via the spawn position/heading (odom's
        # origin+zero-yaw are defined by the robot's pose at spawn, not
        # world axes)
        'dock_odom_goal': (14.7786, 0.7778, -0.7854),
    },
    'table_2': {
        # Table relocated from center (-4,6) to (-4,2) - see big_room.world's
        # comment: (-4,6) left only ~3.6m to the north wall, and a robot that
        # drifted during a failed retreat/recovery cycle there got boxed in
        # between the table, a nearby obstacle, and the wall (tipped over
        # once). (-4,2) gives 8m of clearance to the north wall.
        'dock_world': (-5.10, 2.0),
        'dock_world_yaw': 0.0,
        # world (-2.0, 0.0): open floor, >6m from every wall and every table.
        'approach_odom_goal': (9.90, 1.41),
        'dock_odom_goal': (9.1217, 5.0205, -0.7854),
    },
    'table_3': {
        'dock_world': (7.10, -5.0),
        'dock_world_yaw': 3.14159265,
        # world (3.0, -2.0): open floor, >6m from the east wall and >6m from
        # every table, instead of the original (9.6, -5.0) which sat only
        # ~0.4m from the east wall (worse than table_2's original point).
        'approach_odom_goal': (12.02, -3.54),
        'dock_odom_goal': (12.7987, -8.5560, 2.3562),
    },
}

# world position of each item, plus a z-offset up to a good grasp point
# (near the table's front edge, inside the leg-free overhang strip - see
# models/grasp_table/model.sdf), which table it belongs to, and the literal
# Gazebo model-instance name to use for attach/detach/set-model-state calls.
# item id (the dict key) is kept separate from model_name so that a future
# item can have a semantic id distinct from its Gazebo model name, even
# though today they're identical strings. item world xy = table_center +
# R(table_yaw) . (-0.55, -0.15 bottle / +0.15 glass) - see big_room.world.
ITEMS = {
    'bottle_red':   {'table': 'table_1', 'world': (2.45, 2.85, 0.5), 'grasp_z_offset': 0.10, 'link': 'link', 'model_name': 'bottle_red'},
    'glass_red':    {'table': 'table_1', 'world': (2.45, 3.15, 0.5), 'grasp_z_offset': 0.05, 'link': 'link', 'model_name': 'glass_red'},
    'bottle_green': {'table': 'table_2', 'world': (-4.55, 1.85, 0.5), 'grasp_z_offset': 0.10, 'link': 'link', 'model_name': 'bottle_green'},
    'glass_green':  {'table': 'table_2', 'world': (-4.55, 2.15, 0.5), 'grasp_z_offset': 0.05, 'link': 'link', 'model_name': 'glass_green'},
    'bottle_blue':  {'table': 'table_3', 'world': (6.55, -4.85, 0.5), 'grasp_z_offset': 0.10, 'link': 'link', 'model_name': 'bottle_blue'},
    'glass_blue':   {'table': 'table_3', 'world': (6.55, -5.15, 0.5), 'grasp_z_offset': 0.05, 'link': 'link', 'model_name': 'glass_blue'},
}

ARM_GROUP = 'ur5_manipulator'
GRIPPER_TOPIC = '/rh_p12_rn_position/command'
GRIPPER_OPEN = 0.0
GRIPPER_CLOSE = 1.05
ROBOT_MODEL_NAME = '/'
# rh_p12_rn_base / ee_link are connected via fixed joints and get lumped into
# wrist_3_link during URDF->SDF conversion, so that's the only one that
# actually exists as an independent Gazebo link to attach to.
GRIPPER_LINK = 'wrist_3_link'
GRIPPER_TOUCH_LINKS = [
    GRIPPER_LINK, 'rh_p12_rn_base', 'rh_p12_rn_l1', 'rh_p12_rn_l2', 'rh_p12_rn_r1', 'rh_p12_rn_r2',
    # The wrist folds back close to itself at the 'home' tuck pose, so an
    # attached item's collision geometry naturally touches these neighboring
    # arm links there - without listing them, 'home' becomes an unreachable
    # (self-colliding) goal for as long as anything is attached, which
    # silently broke every retreat-to-home during testing.
    'ee_link', 'wrist_1_link', 'wrist_2_link',
]
# Must match the 'home' group_state in husky_ur3_gripper_moveit_config/config/husky_ur5.srdf
HOME_JOINT_TARGETS = {
    'elbow_joint': 1.93,
    'shoulder_lift_joint': -2.27,
    'shoulder_pan_joint': 1.57,
    'wrist_1_joint': -1.19,
    'wrist_2_joint': -1.57,
    'wrist_3_joint': 0.0,
}


def yaw_from_quat(q):
    _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
    return yaw


class TaskCapabilityServer:
    def __init__(self):
        roscpp_initialize(sys.argv)
        rospy.init_node('task_capability_server', anonymous=False)

        # When launched together with the rest of the stack, this node starts
        # long before move_group is up - MoveGroupCommander's own 5s connect
        # timeout would crash it. Wait for the action server first.
        #
        # Even once the constructor succeeds, the underlying 'move_group'
        # actionlib connection can still be finishing its handshake in the
        # background - a plan/go() call issued right after construction can
        # occasionally get rejected near-instantly (no real planning attempt
        # happens at all), which used to show up as the arm silently failing
        # to tuck in right at the start of the task. Waiting for the server
        # explicitly (same pattern as move_base below) closes that race.
        rospy.loginfo('Waiting for move_group action server...')
        actionlib.SimpleActionClient('move_group', MoveGroupAction).wait_for_server()
        self.group = MoveGroupCommander(ARM_GROUP, wait_for_servers=30.0)
        self.scene = PlanningSceneInterface()

        self.group.set_max_velocity_scaling_factor(0.4)
        self.group.set_max_acceleration_scaling_factor(0.4)
        self.group.set_planning_time(5.0)
        self.group.set_num_planning_attempts(10)

        self.pub_gripper = rospy.Publisher(GRIPPER_TOPIC, Float64, queue_size=10)
        self.pub_cmd = rospy.Publisher('/cmd_vel', Twist, queue_size=10)

        rospy.loginfo('Waiting for move_base action server...')
        self.move_base = actionlib.SimpleActionClient('move_base', MoveBaseAction)
        self.move_base.wait_for_server()

        rospy.loginfo('Waiting for link attacher services...')
        rospy.wait_for_service('/link_attacher_node/attach')
        rospy.wait_for_service('/link_attacher_node/detach')
        self.attach_srv = rospy.ServiceProxy('/link_attacher_node/attach', Attach)
        self.detach_srv = rospy.ServiceProxy('/link_attacher_node/detach', Attach)

        rospy.wait_for_service('/gazebo/set_model_state')
        self.set_model_state_srv = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)

        self._latest_states = None
        rospy.Subscriber('/gazebo/model_states', ModelStates, self._on_states)

        rospy.sleep(1.0)

        # -- action servers -------------------------------------------------
        self._tuck_srv = actionlib.SimpleActionServer(
            'tuck_arm', TuckArmAction, execute_cb=self._on_tuck_arm, auto_start=False)
        self._navigate_srv = actionlib.SimpleActionServer(
            'navigate_to_table', NavigateToTableAction, execute_cb=self._on_navigate_to_table, auto_start=False)
        self._dock_srv = actionlib.SimpleActionServer(
            'dock_at_table', DockAtTableAction, execute_cb=self._on_dock_at_table, auto_start=False)
        self._reach_srv = actionlib.SimpleActionServer(
            'reach_and_grasp_item', ReachAndGraspItemAction, execute_cb=self._on_reach_and_grasp_item, auto_start=False)
        self._retreat_srv = actionlib.SimpleActionServer(
            'retreat_and_return', RetreatAndReturnAction, execute_cb=self._on_retreat_and_return, auto_start=False)
        self._place_srv = actionlib.SimpleActionServer(
            'place_item_gently', PlaceItemGentlyAction, execute_cb=self._on_place_item_gently, auto_start=False)

        for srv in (self._tuck_srv, self._navigate_srv, self._dock_srv,
                    self._reach_srv, self._retreat_srv, self._place_srv):
            srv.start()

        rospy.loginfo('Task capability server ready: tuck_arm, navigate_to_table, '
                       'dock_at_table, reach_and_grasp_item, retreat_and_return, '
                       'place_item_gently.')

    def _on_states(self, msg):
        self._latest_states = msg

    def get_pose(self, model_name):
        while self._latest_states is None and not rospy.is_shutdown():
            rospy.sleep(0.05)
        msg = self._latest_states
        i = msg.name.index(model_name)
        return msg.pose[i]

    def get_robot_xyz_yaw(self):
        pose = self.get_pose(ROBOT_MODEL_NAME)
        return pose.position.x, pose.position.y, pose.position.z, yaw_from_quat(pose.orientation)

    # -- navigation -----------------------------------------------------

    def send_move_base_goal(self, odom_x, odom_y, odom_yaw=None, max_timeout=240.0, retries=2):
        """Sends a goal and retries it (fresh, from wherever the robot ended
        up) if it doesn't succeed - move_base's recovery behaviors clear the
        costmap and rotate to shake off phantom obstacles between attempts,
        so a goal that failed once often succeeds on a second try instead of
        the whole task giving up because one attempt got blocked."""
        state = None
        for attempt in range(retries + 1):
            state = self._send_move_base_goal_once(odom_x, odom_y, odom_yaw, max_timeout)
            if state == actionlib.GoalStatus.SUCCEEDED:
                return state
            if attempt < retries:
                rospy.logwarn('move_base goal ended in state %s, retrying (attempt %d/%d)...', state, attempt + 2, retries + 1)
                rospy.sleep(1.0)
        rospy.logwarn('move_base goal never succeeded after %d attempt(s), continuing with state %s anyway.', retries + 1, state)
        return state

    def _send_move_base_goal_once(self, odom_x, odom_y, odom_yaw, max_timeout):
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = 'odom'
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = odom_x
        goal.target_pose.pose.position.y = odom_y
        if odom_yaw is None:
            goal.target_pose.pose.orientation.w = 1.0
        else:
            q = quaternion_from_euler(0, 0, odom_yaw)
            goal.target_pose.pose.orientation.x = q[0]
            goal.target_pose.pose.orientation.y = q[1]
            goal.target_pose.pose.orientation.z = q[2]
            goal.target_pose.pose.orientation.w = q[3]
        self.move_base.send_goal(goal)

        start = rospy.Time.now()
        terminal_states = (
            actionlib.GoalStatus.SUCCEEDED,
            actionlib.GoalStatus.ABORTED,
            actionlib.GoalStatus.REJECTED,
            actionlib.GoalStatus.RECALLED,
            actionlib.GoalStatus.LOST,
        )
        while not rospy.is_shutdown():
            self.move_base.wait_for_result(rospy.Duration(2.0))
            state = self.move_base.get_state()
            elapsed = (rospy.Time.now() - start).to_sec()
            if state in terminal_states:
                break
            if elapsed > max_timeout:
                rospy.logwarn('move_base goal still active after %.0fs, giving up and cancelling', elapsed)
                self.move_base.cancel_goal()
                self.move_base.wait_for_result(rospy.Duration(5.0))
                break
        rospy.loginfo('move_base result state: %s', self.move_base.get_state())
        return self.move_base.get_state()

    def retrace_return(self):
        """Drive straight back to the start corner in one goal. move_base's
        own global planner already retraces essentially the same corridor it
        used on the way out, and its local costmap/DWA planner already
        reacts continuously to anything unexpected in the way - stepping
        through intermediate waypoints on top of that just adds needless
        stop-and-reorient stutter without helping obstacle avoidance."""
        rospy.loginfo('Driving back to the start corner...')
        # odom's zero-yaw is defined by the robot's heading at spawn, so
        # yaw=0.0 here re-aligns it to exactly how it started out.
        self.send_move_base_goal(0.0, 0.0, odom_yaw=0.0)

    def stop_base(self):
        for _ in range(5):
            self.pub_cmd.publish(Twist())
            rospy.sleep(0.05)

    def back_away(self, distance=0.7, speed=0.1):
        """Reverses straight back before handing off to navigation. Docking
        parks the robot very close to the table (by design, so the arm can
        reach) - turning in place from there risks clipping the table edge or
        a leg, which can wedge the chassis at an angle and stall every
        navigation attempt afterwards. Backing off first gives real clearance
        before any turning happens."""
        start_x, start_y, _, _ = self.get_robot_xyz_yaw()
        rate = rospy.Rate(10)
        start_time = rospy.Time.now()
        while not rospy.is_shutdown():
            x, y, _, _ = self.get_robot_xyz_yaw()
            traveled = math.hypot(x - start_x, y - start_y)
            if traveled >= distance or (rospy.Time.now() - start_time).to_sec() > 6.0:
                break
            cmd = Twist()
            cmd.linear.x = -speed
            self.pub_cmd.publish(cmd)
            rate.sleep()
        self.stop_base()

    def fine_dock(self, target_xy, pos_tol=0.15, timeout=15.0, final_yaw=None):
        """Short closed-loop touch-up after the precise move_base goal, for
        whatever residual error is left. This has no obstacle awareness of its
        own, so it must never just keep pushing forward if something (a table,
        a wall) is blocking it - it detects "not making progress" and stops
        immediately instead of grinding into whatever's in the way.

        Minimizing straight-line distance alone can leave the robot close to
        the target but squared up at an odd angle (e.g. approaching from the
        side rather than facing it head-on) - fine for "somewhere near the
        wall", but bad for "facing the table so the arm can reach forward".
        When final_yaw is given, it also rotates in place to match that
        heading once position is settled."""
        tx, ty = target_xy
        rate = rospy.Rate(10)
        start = rospy.Time.now()
        dist = None
        last_dist = None
        stuck_ticks = 0
        STUCK_TICKS_LIMIT = 25  # ~2.5s at 10Hz with no measurable progress at all
        while not rospy.is_shutdown():
            x, y, _, yaw = self.get_robot_xyz_yaw()
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < pos_tol or (rospy.Time.now() - start).to_sec() > timeout:
                break

            # Any measurable progress at all (even slow) resets the counter -
            # this only trips when it's truly stationary against something,
            # not just moving slower than the raw distance/time would suggest.
            if last_dist is not None and abs(last_dist - dist) < 0.005:
                stuck_ticks += 1
                if stuck_ticks > STUCK_TICKS_LIMIT:
                    rospy.logwarn('Fine dock: not making progress (blocked by something) - stopping at %.2fm instead of pushing into it.', dist)
                    break
            else:
                stuck_ticks = 0
            last_dist = dist

            desired_heading = math.atan2(dy, dx)
            heading_err = math.atan2(math.sin(desired_heading - yaw), math.cos(desired_heading - yaw))

            speed_cap = 0.06 if dist < 0.5 else 0.15
            cmd = Twist()
            cmd.linear.x = max(0.0, min(speed_cap, 0.4 * dist * math.cos(heading_err)))
            cmd.angular.z = max(-0.3, min(0.3, 0.8 * heading_err))
            self.pub_cmd.publish(cmd)
            rate.sleep()
        self.stop_base()
        rospy.loginfo('Fine dock finished, distance to target: %.3f m', dist)

        if final_yaw is not None:
            self._square_up_to(final_yaw)

        return dist

    def _square_up_to(self, target_yaw, tol=0.08, timeout=6.0):
        """Rotates in place to match an absolute world heading - used after
        fine_dock so the robot ends up facing the table properly instead of
        at whatever angle it happened to approach from."""
        rate = rospy.Rate(10)
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            _, _, _, yaw = self.get_robot_xyz_yaw()
            yaw_err = math.atan2(math.sin(target_yaw - yaw), math.cos(target_yaw - yaw))
            if abs(yaw_err) < tol or (rospy.Time.now() - start).to_sec() > timeout:
                break
            cmd = Twist()
            cmd.angular.z = max(-0.25, min(0.25, 0.8 * yaw_err))
            self.pub_cmd.publish(cmd)
            rate.sleep()
        self.stop_base()

    # -- arm / gripper ----------------------------------------------------

    def move_to_relative_pose(self, rx, ry, rz, pitch=1.5708, label='target', speed_scale=None):
        """Plans and executes a move of the gripper to a pose given in
        base_link-relative coordinates. Returns True only if a plan was
        actually found and executed."""
        pose = Pose()
        pose.position.x = rx
        pose.position.y = ry
        pose.position.z = rz
        q = quaternion_from_euler(0, pitch, 0)
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]

        if speed_scale is not None:
            self.group.set_max_velocity_scaling_factor(speed_scale)
            self.group.set_max_acceleration_scaling_factor(speed_scale)

        rospy.loginfo('Moving to %s at base_link-relative (%.3f, %.3f, %.3f)', label, rx, ry, rz)
        self.group.set_pose_target(pose)
        plan = self.group.plan()
        # moveit_commander in Noetic returns (success, trajectory, planning_time, error_code)
        if isinstance(plan, tuple):
            plan_ok, trajectory = plan[0], plan[1]
        else:
            trajectory = plan
            plan_ok = bool(trajectory.joint_trajectory.points)

        if not plan_ok:
            rospy.logwarn('Move to %s: FAILED to find a plan.', label)
            self.group.clear_pose_targets()
            if speed_scale is not None:
                self.group.set_max_velocity_scaling_factor(0.4)
                self.group.set_max_acceleration_scaling_factor(0.4)
            return False

        exec_ok = self.group.execute(trajectory, wait=True)
        self.group.stop()
        self.group.clear_pose_targets()
        if speed_scale is not None:
            self.group.set_max_velocity_scaling_factor(0.4)
            self.group.set_max_acceleration_scaling_factor(0.4)
        rospy.loginfo('Move to %s: plan found, execute reported %s', label, exec_ok)
        # execute()'s flag is unreliable in both directions (same as go()), and a
        # plan merely being found says nothing about the arm having got there -
        # a controller abort mid-trajectory used to be treated as a successful
        # reach, so the item got attached from a wrong, half-extended pose and
        # the arm could never tuck afterwards. Judge by where the gripper is.
        cur = self.group.get_current_pose().pose.position
        err = math.sqrt((cur.x - rx) ** 2 + (cur.y - ry) ** 2 + (cur.z - rz) ** 2)
        if err > 0.08:
            rospy.logwarn('Move to %s: gripper ended %.3fm from the target - treating as failed.', label, err)
            return False
        return True

    def reach_item(self, item_name):
        info = ITEMS[item_name]
        ox, oy, oz = info['world']
        oz += info['grasp_z_offset']

        x, y, z, yaw = self.get_robot_xyz_yaw()
        dx, dy, dz = ox - x, oy - y, oz - z
        rx = dx * math.cos(yaw) + dy * math.sin(yaw)
        ry = -dx * math.sin(yaw) + dy * math.cos(yaw)

        # Docking distance to the table varies run to run (it's whatever the
        # obstacle-safe stuck-detection in fine_dock allows), so the straight
        # -down approach can occasionally land right at the edge of the arm's
        # reach and fail to find a plan. A wider spread of wrist tilts often
        # still reaches the same point via a different arm configuration -
        # this matters more now that the dock stands further back from the
        # table (see DOCK_WORLD), which gives the planner less slack.
        for i, pitch in enumerate((1.5708, 1.3, 1.8, 1.0, 2.1, 0.7, 2.4)):
            ok = self.move_to_relative_pose(rx, ry, dz, pitch=pitch, label=item_name)
            if ok:
                return True, i
        rospy.logwarn('Reach %s: object out of reach on every approach angle tried, not grasping.', item_name)
        return False, 6

    def place_item_gently(self, item_name):
        """Lowers the arm close to the ground in front of the robot before
        releasing, instead of just opening the gripper wherever 'home' happens
        to leave it - so the item settles onto the floor rather than dropping
        from height and bouncing/rolling away from the robot. Moves slowly and
        waits for everything to fully settle before releasing: the item is
        rigidly attached, so if it's still carrying any motion from the arm
        when detached, it flies off like it was thrown instead of placed.

        Straight ahead of the base_link (y=0) is an unreachable dead zone for
        this arm's rotated mount, and even off to the proven-good side, going
        low and close in at the same time runs into self-collision - so this
        tries a few candidate spots ordered lowest/gentlest first, falling
        back to a higher (but still well below 'home') spot if the lower
        ones don't find a plan."""
        ok = False
        for rx, ry, rz in ((0.50, -0.45, 0.10), (0.50, -0.45, 0.20), (0.50, -0.55, 0.10), (0.55, -0.15, 0.40)):
            ok = self.move_to_relative_pose(rx, ry, rz, label='ground placement spot', speed_scale=0.1)
            if ok:
                break
            # Firing the next planning request immediately back-to-back can
            # get instantly rejected by move_group's action server before it
            # finishes bookkeeping on the last one, which looks identical to
            # a real "no plan found" - a short pause between candidates gives
            # it room to actually attempt each one.
            rospy.sleep(0.5)
        if not ok:
            rospy.logwarn('Could not lower to a ground placement pose, releasing from the current height instead.')

        rospy.sleep(1.0)  # let any residual arm/attached-object motion fully die out
        self.set_gripper(GRIPPER_OPEN)
        rospy.sleep(0.3)
        self.detach_item(item_name)
        rospy.sleep(0.3)  # let it settle under gravity before the arm moves away again
        return ok

    def retreat_arm(self, attempts=3):
        # go() occasionally comes back False on the first try (a transient
        # planning hiccup, not a real reachability problem - 'home' is a
        # verified-reachable, collision-free state). Silently accepting that
        # used to leave the arm sitting out at whatever pose it was last in
        # instead of actually tucked in, which is what let the still-
        # extended arm (with the grasped item rigidly attached) get dragged
        # into the table by the base's next move - retrying instead of
        # giving up after one failure closes that hole.
        #
        # go()'s return value is unreliable here (has been seen reporting
        # False even when the arm genuinely reached 'home'), so retrying
        # blindly off of that alone risks sending another full trajectory
        # even when the arm is already there - which is how a joint ended up
        # wound to multiple extra rotations in testing. Checking the actual
        # joint state after each attempt (ground truth) instead of trusting
        # the reported status avoids that.
        if self._near_home():
            return True
        for attempt in range(attempts):
            try:
                self.group.set_named_target('home')
                self.group.go(wait=True)
                self.group.stop()
                self.group.clear_pose_targets()
            except Exception as e:
                rospy.logwarn('Retreat to home attempt %d/%d raised: %s', attempt + 1, attempts, e)
            if self._near_home():
                return True
            rospy.sleep(1.0)
        rospy.logwarn('Retreat to home still not close to home after %d attempt(s).', attempts)
        return False

    def _near_home(self, tol=0.15, settle=1.5):
        # Right after go() returns, /joint_states can still lag the trajectory's
        # final point - a single immediate sample is a likely cause of the
        # "reached home but reported not near" flakiness. Poll briefly so a
        # merely-late reading isn't mistaken for a real failure.
        deadline = rospy.Time.now() + rospy.Duration(settle)
        while True:
            current = dict(zip(self.group.get_active_joints(), self.group.get_current_joint_values()))
            if all(abs(current.get(j, float('inf')) - v) < tol for j, v in HOME_JOINT_TARGETS.items()):
                return True
            if rospy.Time.now() >= deadline or rospy.is_shutdown():
                return False
            rospy.sleep(0.2)

    def set_gripper(self, value):
        msg = Float64()
        msg.data = value
        for _ in range(5):
            self.pub_gripper.publish(msg)
            rospy.sleep(0.2)

    def snap_object_to_gripper(self, item_name):
        """The MoveIt group's tip link (rh_p12_rn_base) is the gripper's mount,
        not the point between the fingers, so commanding the arm to the item's
        exact position leaves the object visually offset from the gripper.
        Since grasping is done via a rigid attach rather than real contact
        physics anyway, snap the object's pose to wherever the gripper tip
        actually ended up right before attaching, so it reads as properly
        held instead of floating beside the gripper."""
        ee_pose = self.group.get_current_pose().pose
        x, y, z, yaw = self.get_robot_xyz_yaw()
        lx, ly, lz = ee_pose.position.x, ee_pose.position.y, ee_pose.position.z
        wx = x + lx * math.cos(yaw) - ly * math.sin(yaw)
        wy = y + lx * math.sin(yaw) + ly * math.cos(yaw)
        wz = z + lz

        ms = ModelState()
        ms.model_name = ITEMS[item_name]['model_name']
        ms.pose.position.x = wx
        ms.pose.position.y = wy
        ms.pose.position.z = wz
        ms.pose.orientation.w = 1.0
        ms.reference_frame = 'world'
        self.set_model_state_srv(ms)

    def attach_item(self, item_name):
        model_name = ITEMS[item_name]['model_name']
        req = AttachRequest()
        req.model_name_1 = ROBOT_MODEL_NAME
        req.link_name_1 = GRIPPER_LINK
        req.model_name_2 = model_name
        req.link_name_2 = ITEMS[item_name]['link']
        self.attach_srv(req)
        rospy.loginfo('Attached %s to gripper', model_name)

        # The link_attacher call above is Gazebo-physics-only - MoveIt's
        # planner has no idea the item exists, so a later plan (e.g. the
        # retreat-to-home trajectory) can happily sweep the now-rigidly-
        # attached item straight through the table. Registering a generous
        # bounding sphere as an attached collision object makes the planner
        # route around obstacles as if the item were part of the arm.
        #
        # Sized to the actual bottle/glass (body radius ~0.035m) plus a
        # modest margin - not a generously "safe" oversized guess. A bigger
        # sphere sounds safer but isn't free: it also makes the planner
        # treat the gripper as far bulkier than it really is, which blocked
        # every low placement pose in testing (the gentle ground-placement
        # move happens before detach, so the sphere is still attached then).
        pose = PoseStamped()
        pose.header.frame_id = GRIPPER_LINK
        pose.pose.orientation.w = 1.0
        self.scene.add_sphere(model_name, pose, radius=0.07)
        self.group.attach_object(model_name, GRIPPER_LINK, touch_links=GRIPPER_TOUCH_LINKS)

    def detach_item(self, item_name):
        model_name = ITEMS[item_name]['model_name']
        req = AttachRequest()
        req.model_name_1 = ROBOT_MODEL_NAME
        req.link_name_1 = GRIPPER_LINK
        req.model_name_2 = model_name
        req.link_name_2 = ITEMS[item_name]['link']
        self.detach_srv(req)
        rospy.loginfo('Detached %s from gripper', model_name)

        self.group.detach_object(model_name)
        self.scene.remove_world_object(model_name)

    # -- action-server callbacks -----------------------------------------

    def _on_tuck_arm(self, goal):
        rospy.loginfo('[tuck_arm] tucking the arm...')
        ok = self.retreat_arm()
        self._tuck_srv.set_succeeded(TuckArmResult(success=ok))

    def _on_navigate_to_table(self, goal):
        table = TABLES.get(goal.table_id)
        if table is None:
            rospy.logwarn('[navigate_to_table] unknown table_id: %s', goal.table_id)
            self._navigate_srv.set_aborted(NavigateToTableResult(success=False, distance_remaining=-1.0))
            return
        rospy.loginfo('[navigate_to_table] driving toward %s...', goal.table_id)
        state = self.send_move_base_goal(*table['approach_odom_goal'])
        success = (state == actionlib.GoalStatus.SUCCEEDED)
        x, y, _, _ = self.get_robot_xyz_yaw()
        dist = math.hypot(x - table['dock_world'][0], y - table['dock_world'][1])
        self._navigate_srv.set_succeeded(NavigateToTableResult(success=success, distance_remaining=dist))

    def _on_dock_at_table(self, goal):
        table = TABLES.get(goal.table_id)
        if table is None:
            rospy.logwarn('[dock_at_table] unknown table_id: %s', goal.table_id)
            self._dock_srv.set_aborted(DockAtTableResult(success=False, failure_reason='unknown table_id', distance_to_dock=-1.0))
            return

        rospy.loginfo('[dock_at_table] docking at %s...', goal.table_id)
        # retries=0: fine_dock() right after does the actual precision work
        # regardless of whether this exact goal is reported as reached, so
        # repeating the same near-the-table goal on failure just burns time
        # (each attempt takes ~30s) without meaningfully improving the result.
        self.send_move_base_goal(*table['dock_odom_goal'], retries=0)
        self.fine_dock(table['dock_world'], final_yaw=table['dock_world_yaw'])

        x, y, _, _ = self.get_robot_xyz_yaw()
        dist = math.hypot(x - table['dock_world'][0], y - table['dock_world'][1])

        # fine_dock's own controller can't route around anything - if it got
        # stuck far short of the table (some obstacle happened to land in its
        # straight-line path this run), give move_base's real path planner
        # another shot at closing the gap.
        if dist > 0.8:
            rospy.logwarn('Still %.1fm from the table after fine dock - retrying with full path planning instead of a straight line.', dist)
            self.send_move_base_goal(*table['dock_odom_goal'], retries=1)
            self.fine_dock(table['dock_world'], final_yaw=table['dock_world_yaw'])
            x, y, _, _ = self.get_robot_xyz_yaw()
            dist = math.hypot(x - table['dock_world'][0], y - table['dock_world'][1])

        # Whether >2.0m away still counts as a hopeless failure (and what to
        # do about it - abort the whole task, try another table, etc.) is a
        # task-level decision for the caller, not this action; here we just
        # report the honest final distance and a best-effort success flag.
        success = dist <= 2.0
        reason = '' if success else ('still %.1fm from the table, likely blocked by an obstacle' % dist)
        self._dock_srv.set_succeeded(DockAtTableResult(success=success, failure_reason=reason, distance_to_dock=dist))

    def _on_reach_and_grasp_item(self, goal):
        item_name = goal.item_id
        if item_name not in ITEMS:
            rospy.logwarn('[reach_and_grasp_item] unknown item_id: %s', item_name)
            self._reach_srv.set_aborted(ReachAndGraspItemResult(success=False, pitch_attempt_index=-1))
            return

        rospy.loginfo('[reach_and_grasp_item] reaching for %s...', item_name)
        self.set_gripper(GRIPPER_OPEN)
        reached, pitch_idx = self.reach_item(item_name)

        if not reached:
            self._reach_srv.set_succeeded(ReachAndGraspItemResult(success=False, pitch_attempt_index=pitch_idx))
            return

        rospy.loginfo('[reach_and_grasp_item] grasping %s...', item_name)
        self.set_gripper(GRIPPER_CLOSE)
        rospy.sleep(0.3)
        self.snap_object_to_gripper(item_name)
        self.attach_item(item_name)
        self._reach_srv.set_succeeded(ReachAndGraspItemResult(success=True, pitch_attempt_index=pitch_idx))

    def _on_retreat_and_return(self, goal):
        rospy.loginfo('[retreat_and_return] retracting arm and returning to start...')
        tuck_ok = self.retreat_arm()
        self.back_away()
        self.retrace_return()

        x, y, _, _ = self.get_robot_xyz_yaw()
        dist_from_spawn = math.hypot(x - SPAWN_WORLD[0], y - SPAWN_WORLD[1])
        if dist_from_spawn > 2.0:
            rospy.logwarn('Still %.1fm from the start corner after retracing - creeping closer.', dist_from_spawn)
            self.fine_dock(SPAWN_WORLD[:2], pos_tol=1.0, timeout=30.0)
            x, y, _, _ = self.get_robot_xyz_yaw()
            dist_from_spawn = math.hypot(x - SPAWN_WORLD[0], y - SPAWN_WORLD[1])

        success = tuck_ok and dist_from_spawn <= 2.0
        self._retreat_srv.set_succeeded(RetreatAndReturnResult(success=success, distance_from_spawn=dist_from_spawn))

    def _on_place_item_gently(self, goal):
        item_name = goal.item_id
        if item_name not in ITEMS:
            rospy.logwarn('[place_item_gently] unknown item_id: %s', item_name)
            self._place_srv.set_aborted(PlaceItemGentlyResult(success=False))
            return
        rospy.loginfo('[place_item_gently] placing %s down...', item_name)
        ok = self.place_item_gently(item_name)
        self._place_srv.set_succeeded(PlaceItemGentlyResult(success=ok))


def main():
    TaskCapabilityServer()
    rospy.spin()


if __name__ == '__main__':
    main()
