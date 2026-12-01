#!/usr/bin/env python3
"""
Interactive task-assignment demo for the big_room world.

Prompts for "bottle" or "glass" and the robot will:
  1. Drive across the room through the obstacle field to the table
     (move_base, husky_ur3_nav_without_map's mapless/reactive navigation).
  2. Fine-dock at a precise standoff point next to the table.
  3. Reach the arm to the requested item and rigidly attach it to the
     gripper via gazebo_ros_link_attacher (physical friction-grasping
     with this gripper/object size is unreliable in Gazebo classic).
  4. Retract the arm and drive back to the starting corner.
  5. Release the item there.

Object and dock positions are specific to husky_ur3_gazebo/worlds/big_room.world.
Uses Gazebo ground-truth model poses (ModelStates) to compute the arm's
target pose at runtime, so it self-corrects for any small navigation/docking
error instead of relying on a single hardcoded offset.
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

# ---------------------------------------------------------------------------
# World-specific constants (husky_ur3_gazebo/worlds/big_room.world)
# ---------------------------------------------------------------------------
SPAWN_WORLD = (-8.0, -8.0, 0.7854)          # x, y, yaw the robot spawns at
# Standoff point next to the table. Despite the UR5's much longer reach, this
# rig's *usable* reach margin (once the raised arm mount - see
# ur5_robot_gripper.urdf.xacro - and the tightened elbow joint limit are
# accounted for) turned out to be close to the original UR3 distance:
# pulling the dock back even 0.15m (to give the arm more visual clearance
# from the table) made the grasp consistently unreachable in testing, even
# with a wide spread of wrist tilts. Keeping the proven distance here rather
# than trading task success for standoff room.
DOCK_WORLD = (1.90, 3.0)                     # standoff point next to the table
DOCK_WORLD_YAW = 0.0                         # world heading that faces the table from DOCK_WORLD
APPROACH_ODOM_GOAL = (14.0, 0.0)             # coarse move_base goal (odom frame)
# precise second goal (odom frame) for the exact dock point/heading, computed
# from DOCK_WORLD via the spawn position/heading (odom's origin+zero-yaw are
# defined by the robot's pose at spawn, not world axes)
DOCK_ODOM_GOAL = (14.7786, 0.7778, -0.7854)

# world position of each item, plus a z-offset up to a good grasp point
# (near the table's front edge, inside the leg-free overhang strip - see
# models/table/model.sdf)
ITEMS = {
    'bottle': {'world': (2.45, 2.85, 0.5), 'grasp_z_offset': 0.10, 'link': 'link'},
    'glass':  {'world': (2.45, 3.15, 0.5), 'grasp_z_offset': 0.05, 'link': 'link'},
}

ARM_GROUP = 'ur5_manipulator'  # was 'ur3_manipulator' - switched to the UR5 arm variant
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


class TaskRunner:
    def __init__(self):
        roscpp_initialize(sys.argv)
        rospy.init_node('task_assignment', anonymous=True)

        self.group = MoveGroupCommander(ARM_GROUP)
        self.scene = PlanningSceneInterface()

        # MoveGroupCommander's constructor returns as soon as it has a robot
        # model and current state, but the underlying 'move_group' actionlib
        # connection can still be finishing its handshake in the background -
        # a plan/go() call issued right after construction can occasionally
        # get rejected near-instantly (no real planning attempt happens at
        # all) because of this, which used to show up as the arm silently
        # failing to tuck in right at the start of the task. Waiting for the
        # server explicitly here (same pattern as move_base below) closes
        # that race instead of papering over it with blind retries later.
        rospy.loginfo('Waiting for move_group action server...')
        actionlib.SimpleActionClient('move_group', MoveGroupAction).wait_for_server()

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
        rospy.loginfo('Task runner ready.')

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
        for pitch in (1.5708, 1.3, 1.8, 1.0, 2.1, 0.7, 2.4):
            ok = self.move_to_relative_pose(rx, ry, dz, pitch=pitch, label=item_name)
            if ok:
                return True
        rospy.logwarn('Reach %s: object out of reach on every approach angle tried, not grasping.', item_name)
        return False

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
            return
        for attempt in range(attempts):
            try:
                self.group.set_named_target('home')
                self.group.go(wait=True)
                self.group.stop()
                self.group.clear_pose_targets()
            except Exception as e:
                rospy.logwarn('Retreat to home attempt %d/%d raised: %s', attempt + 1, attempts, e)
            if self._near_home():
                return
            rospy.sleep(1.0)
        rospy.logwarn('Retreat to home still not close to home after %d attempt(s).', attempts)

    def _near_home(self, tol=0.15):
        current = dict(zip(self.group.get_active_joints(), self.group.get_current_joint_values()))
        return all(abs(current.get(j, float('inf')) - v) < tol for j, v in HOME_JOINT_TARGETS.items())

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
        ms.model_name = item_name
        ms.pose.position.x = wx
        ms.pose.position.y = wy
        ms.pose.position.z = wz
        ms.pose.orientation.w = 1.0
        ms.reference_frame = 'world'
        self.set_model_state_srv(ms)

    def attach_item(self, item_name):
        req = AttachRequest()
        req.model_name_1 = ROBOT_MODEL_NAME
        req.link_name_1 = GRIPPER_LINK
        req.model_name_2 = item_name
        req.link_name_2 = ITEMS[item_name]['link']
        self.attach_srv(req)
        rospy.loginfo('Attached %s to gripper', item_name)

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
        self.scene.add_sphere(item_name, pose, radius=0.07)
        self.group.attach_object(item_name, GRIPPER_LINK, touch_links=GRIPPER_TOUCH_LINKS)

    def detach_item(self, item_name):
        req = AttachRequest()
        req.model_name_1 = ROBOT_MODEL_NAME
        req.link_name_1 = GRIPPER_LINK
        req.model_name_2 = item_name
        req.link_name_2 = ITEMS[item_name]['link']
        self.detach_srv(req)
        rospy.loginfo('Detached %s from gripper', item_name)

        self.group.detach_object(item_name)
        self.scene.remove_world_object(item_name)

    # -- full task --------------------------------------------------------

    def run(self, item_name):
        if item_name not in ITEMS:
            rospy.logwarn('Unknown item: %s', item_name)
            return

        rospy.loginfo('=== Task: fetch the %s ===', item_name)

        rospy.loginfo('Tucking the arm in before driving...')
        self.retreat_arm()

        rospy.loginfo('Phase 1/6: driving across the room through the obstacles...')
        self.send_move_base_goal(*APPROACH_ODOM_GOAL)

        rospy.loginfo('Phase 2/6: precise docking next to the table...')
        # retries=0: fine_dock() right after does the actual precision work
        # regardless of whether this exact goal is reported as reached, so
        # repeating the same near-the-table goal on failure just burns time
        # (each attempt takes ~30s) without meaningfully improving the result.
        self.send_move_base_goal(*DOCK_ODOM_GOAL, retries=0)
        self.fine_dock(DOCK_WORLD, final_yaw=DOCK_WORLD_YAW)

        # fine_dock's own controller can't route around anything - if it got
        # stuck far short of the table (some obstacle happened to land in its
        # straight-line path this run), give move_base's real path planner
        # another shot at closing the gap before falling back to reach_item.
        x, y, _, _ = self.get_robot_xyz_yaw()
        dist_to_dock = math.hypot(x - DOCK_WORLD[0], y - DOCK_WORLD[1])
        if dist_to_dock > 0.8:
            rospy.logwarn('Still %.1fm from the table after fine dock - retrying with full path planning instead of a straight line.', dist_to_dock)
            self.send_move_base_goal(*DOCK_ODOM_GOAL, retries=1)
            self.fine_dock(DOCK_WORLD, final_yaw=DOCK_WORLD_YAW)
            x, y, _, _ = self.get_robot_xyz_yaw()
            dist_to_dock = math.hypot(x - DOCK_WORLD[0], y - DOCK_WORLD[1])

        # Still nowhere near the table after both docking attempts - a real
        # obstacle is blocking the way this run, not just a minor overshoot.
        # Trying to reach from here would compute a nonsense multi-meter
        # "relative" offset to the item and fail every approach angle, which
        # just muddies the log with a misleading "out of reach" warning
        # instead of the real story: navigation couldn't get there.
        if dist_to_dock > 2.0:
            rospy.logwarn('Could not get close to the table (%.1fm away, blocked by an obstacle) - aborting instead of attempting a hopeless reach.', dist_to_dock)
            self.retreat_arm()
            self.retrace_return()
            rospy.loginfo('=== Task failed: could not reach the table ===')
            return

        rospy.loginfo('Phase 3/6: reaching for the %s...', item_name)
        self.set_gripper(GRIPPER_OPEN)
        reached = self.reach_item(item_name)

        if not reached:
            rospy.logwarn('Could not reach the %s - aborting grasp and returning empty-handed.', item_name)
            self.retreat_arm()
            self.back_away()
            self.retrace_return()
            x, y, _, _ = self.get_robot_xyz_yaw()
            if math.hypot(x - SPAWN_WORLD[0], y - SPAWN_WORLD[1]) > 2.0:
                self.fine_dock(SPAWN_WORLD[:2], pos_tol=1.0, timeout=30.0)
            rospy.loginfo('=== Task failed: could not reach %s ===', item_name)
            return

        rospy.loginfo('Phase 4/6: grasping...')
        self.set_gripper(GRIPPER_CLOSE)
        rospy.sleep(0.3)
        self.snap_object_to_gripper(item_name)
        self.attach_item(item_name)

        rospy.loginfo('Phase 5/6: retracting arm and returning to start...')
        self.retreat_arm()
        self.back_away()
        self.retrace_return()

        x, y, _, _ = self.get_robot_xyz_yaw()
        dist_from_spawn = math.hypot(x - SPAWN_WORLD[0], y - SPAWN_WORLD[1])
        if dist_from_spawn > 2.0:
            rospy.logwarn('Still %.1fm from the start corner after retracing - creeping closer before releasing.', dist_from_spawn)
            self.fine_dock(SPAWN_WORLD[:2], pos_tol=1.0, timeout=30.0)

        rospy.loginfo('Phase 6/6: placing the %s down gently...', item_name)
        self.place_item_gently(item_name)
        self.retreat_arm()

        rospy.loginfo('=== Task complete: %s delivered ===', item_name)


def main():
    runner = TaskRunner()
    print('\nTask assignment ready. Type "bottle" or "glass" (or "quit"):')
    while not rospy.is_shutdown():
        try:
            cmd = input('> ').strip().lower()
        except EOFError:
            break
        if cmd in ('quit', 'exit'):
            break
        if cmd not in ITEMS:
            print('Please type "bottle" or "glass".')
            continue
        runner.run(cmd)
        print('\nType "bottle" or "glass" (or "quit"):')


if __name__ == '__main__':
    main()
