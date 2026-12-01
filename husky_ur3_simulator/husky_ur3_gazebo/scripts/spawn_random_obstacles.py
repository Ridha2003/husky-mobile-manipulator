#!/usr/bin/env python3
"""
Spawns a random field of box obstacles in big_room.world each launch, so the
robot has to rely on move_base's reactive obstacle avoidance instead of a
fixed, memorizable layout.

Positions are rejection-sampled to stay clear of the spawn corner, the table,
the room walls, and each other, leaving enough gaps for the ~1m-wide Husky
to actually get through.
"""
import random

import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose

SPAWN_CORNER = (-8.0, -8.0)
# Three tables now (see big_room.world) instead of one, spread around the
# room - each keeps its own clearance bubble.
TABLE_CENTERS = [(3.0, 3.0), (-4.0, 2.0), (6.0, -5.0)]
# Obstacle CENTERS are clamped to +-ROOM_HALF_EXTENT, but their face can
# still reach ROOM_HALF_EXTENT + MAX_SIZE/2 - with the old 9.0 and
# MAX_SIZE=1.1, that left only ~0.45m from an obstacle's face to the wall
# (at +-10), nowhere near enough clearance for the robot to pass between
# them. This caused repeated real stalls tonight: an obstacle near a wall
# pinched off the return corridor from three different directions (near
# table_2, near table_3's original spot, and along the plain spawn-return
# path), not just at one fixed trouble spot - so the fix needs to apply
# everywhere, not just near the tables. 7.5 leaves >=1.95m of clear floor
# from any obstacle's face to any wall.
ROOM_HALF_EXTENT = 7.5
NUM_OBSTACLES = 15
MIN_SIZE, MAX_SIZE = 0.8, 1.1
CLEARANCE_FROM_SPAWN = 3.0
# Widened from 3.0: an obstacle landed at 2.96m from table_2's dock (just
# outside the old radius) and sat almost exactly on the straight-line path
# back to spawn, causing move_base to get genuinely stuck (DWA repeatedly
# failing to produce a path) during retrace_return - and the robot took
# physical damage (tipped over) from the resulting collision-recovery
# thrashing. More margin here gives the local planner room to route around
# whatever obstacle ends up nearest a table.
CLEARANCE_FROM_TABLE = 4.0
# The robot's nav footprint is extended forward (to cover the arm) and its
# inflation radius grew too, so obstacles need more room between them than
# before for a reliably passable gap - too tight and the planner has nowhere
# safe to route the arm-inclusive footprint through. Kept at the original
# proven value (not relaxed for 15 obstacles/3 tables as first tried): a
# live test with it relaxed to 2.9 produced a real chokepoint the DWA local
# planner couldn't get through ("DWA planner failed to produce path", 3
# attempts, all aborted) - MAX_ATTEMPTS_PER_OBSTACLE below already gives
# rejection sampling plenty of room to still place all 15 obstacles at the
# stricter spacing.
CLEARANCE_BETWEEN_OBSTACLES = 3.2
MAX_ATTEMPTS_PER_OBSTACLE = 500

BOX_SDF = """<?xml version="1.0"?>
<sdf version="1.4">
  <model name="{name}">
    <static>1</static>
    <link name="link">
      <collision name="collision">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
      </collision>
      <visual name="visual">
        <geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><script><name>Gazebo/Orange</name></script></material>
      </visual>
    </link>
  </model>
</sdf>"""


def far_enough(x, y, placed):
    if (x - SPAWN_CORNER[0]) ** 2 + (y - SPAWN_CORNER[1]) ** 2 < CLEARANCE_FROM_SPAWN ** 2:
        return False
    for (tx, ty) in TABLE_CENTERS:
        if (x - tx) ** 2 + (y - ty) ** 2 < CLEARANCE_FROM_TABLE ** 2:
            return False
    for (px, py) in placed:
        if (x - px) ** 2 + (y - py) ** 2 < CLEARANCE_BETWEEN_OBSTACLES ** 2:
            return False
    return True


def main():
    rospy.init_node('spawn_random_obstacles')
    seed = rospy.get_param('~seed', None)
    rng = random.Random(seed)

    rospy.wait_for_service('/gazebo/spawn_sdf_model')
    spawn_srv = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)

    placed = []
    for i in range(NUM_OBSTACLES):
        x = y = None
        for _ in range(MAX_ATTEMPTS_PER_OBSTACLE):
            cx = rng.uniform(-ROOM_HALF_EXTENT, ROOM_HALF_EXTENT)
            cy = rng.uniform(-ROOM_HALF_EXTENT, ROOM_HALF_EXTENT)
            if far_enough(cx, cy, placed):
                x, y = cx, cy
                break
        if x is None:
            rospy.logwarn('Could not place obstacle %d after %d attempts, skipping', i, MAX_ATTEMPTS_PER_OBSTACLE)
            continue

        placed.append((x, y))
        sx = round(rng.uniform(MIN_SIZE, MAX_SIZE), 2)
        sy = round(rng.uniform(MIN_SIZE, MAX_SIZE), 2)
        sz = 1.2
        name = 'obstacle_%d' % i

        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = sz / 2.0
        pose.orientation.w = 1.0

        sdf = BOX_SDF.format(name=name, sx=sx, sy=sy, sz=sz)
        spawn_srv(name, sdf, '', pose, 'world')
        rospy.loginfo('Spawned %s at (%.2f, %.2f) size (%.2f, %.2f, %.2f)', name, x, y, sx, sy, sz)

    rospy.loginfo('Spawned %d/%d random obstacles', len(placed), NUM_OBSTACLES)


if __name__ == '__main__':
    main()
