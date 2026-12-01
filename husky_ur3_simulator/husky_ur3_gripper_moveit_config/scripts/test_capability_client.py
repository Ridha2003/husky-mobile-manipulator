#!/usr/bin/env python3
"""
Throwaway actionlib-client test script for task_capability_server.py.

Stands in for the future BT.CPP orchestrator: drives the six capability
actions in the same sequence and with the same task-level recovery logic
that used to live inside task_assignment.py's TaskRunner.run(), but now
issued as separate action calls against a running task_capability_server
node instead of direct Python method calls. This is Phase 1's verification
script - if the fetch-and-return behaviour it produces matches the original
stdin-driven task_assignment.py exactly, the actionlib refactor introduced
no regression.

Usage: rosrun husky_ur3_gripper_moveit_config test_capability_client.py bottle
       rosrun husky_ur3_gripper_moveit_config test_capability_client.py glass
"""
import sys
import rospy
import actionlib

from husky_task_actions.msg import (
    TuckArmAction, TuckArmGoal,
    NavigateToTableAction, NavigateToTableGoal,
    DockAtTableAction, DockAtTableGoal,
    ReachAndGraspItemAction, ReachAndGraspItemGoal,
    RetreatAndReturnAction, RetreatAndReturnGoal,
    PlaceItemGentlyAction, PlaceItemGentlyGoal,
)

TABLE_ID = 'table_1'


def wait_and_connect(name, action_cls):
    client = actionlib.SimpleActionClient(name, action_cls)
    rospy.loginfo('Waiting for %s action server...', name)
    client.wait_for_server()
    return client


def call(client, goal, timeout=180.0):
    client.send_goal(goal)
    finished = client.wait_for_result(rospy.Duration(timeout))
    if not finished:
        rospy.logwarn('Action timed out after %.0fs, cancelling.', timeout)
        client.cancel_goal()
        client.wait_for_result(rospy.Duration(5.0))
    return client.get_result()


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('bottle', 'glass'):
        print('Usage: test_capability_client.py <bottle|glass>')
        sys.exit(1)
    item_id = sys.argv[1]

    rospy.init_node('test_capability_client', anonymous=True)

    tuck = wait_and_connect('tuck_arm', TuckArmAction)
    navigate = wait_and_connect('navigate_to_table', NavigateToTableAction)
    dock = wait_and_connect('dock_at_table', DockAtTableAction)
    reach = wait_and_connect('reach_and_grasp_item', ReachAndGraspItemAction)
    retreat = wait_and_connect('retreat_and_return', RetreatAndReturnAction)
    place = wait_and_connect('place_item_gently', PlaceItemGentlyAction)

    rospy.loginfo('=== Task: fetch the %s ===', item_id)

    rospy.loginfo('Tucking the arm in before driving...')
    call(tuck, TuckArmGoal())

    rospy.loginfo('Phase 1/6: driving across the room through the obstacles...')
    call(navigate, NavigateToTableGoal(table_id=TABLE_ID))

    rospy.loginfo('Phase 2/6: precise docking next to the table...')
    dock_result = call(dock, DockAtTableGoal(table_id=TABLE_ID))

    if dock_result is None or not dock_result.success:
        rospy.logwarn('Could not get close to the table (%s) - aborting instead of attempting a hopeless reach.',
                       dock_result.failure_reason if dock_result else 'no result')
        call(tuck, TuckArmGoal())
        call(retreat, RetreatAndReturnGoal())
        rospy.loginfo('=== Task failed: could not reach the table ===')
        return

    rospy.loginfo('Phase 3/6: reaching for the %s...', item_id)
    reach_result = call(reach, ReachAndGraspItemGoal(item_id=item_id))

    if reach_result is None or not reach_result.success:
        rospy.logwarn('Could not reach the %s - aborting grasp and returning empty-handed.', item_id)
        call(tuck, TuckArmGoal())
        call(retreat, RetreatAndReturnGoal())
        rospy.loginfo('=== Task failed: could not reach %s ===', item_id)
        return

    rospy.loginfo('Phase 4/6: grasped.')

    rospy.loginfo('Phase 5/6: retracting arm and returning to start...')
    call(retreat, RetreatAndReturnGoal())

    rospy.loginfo('Phase 6/6: placing the %s down gently...', item_id)
    call(place, PlaceItemGentlyGoal(item_id=item_id))
    call(tuck, TuckArmGoal())

    rospy.loginfo('=== Task complete: %s delivered ===', item_id)


if __name__ == '__main__':
    main()
