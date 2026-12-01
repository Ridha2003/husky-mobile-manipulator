#!/usr/bin/env python3
"""Throwaway test client for the BT orchestrator's fetch_item_task action.
Sends one goal for whatever item_id is given on the command line and waits
for the result - stands in for a GUI click during Phase 4 regression testing."""
import sys

import actionlib
import rospy
from husky_task_actions.msg import FetchItemTaskAction, FetchItemTaskGoal


def main():
    item_id = sys.argv[1] if len(sys.argv) > 1 else 'bottle_red'
    rospy.init_node('test_fetch_item_client')
    client = actionlib.SimpleActionClient('fetch_item_task', FetchItemTaskAction)
    rospy.loginfo('Waiting for fetch_item_task action server...')
    client.wait_for_server()
    rospy.loginfo('=== Task: fetch %s ===', item_id)
    client.send_goal(FetchItemTaskGoal(item_id=item_id),
                      feedback_cb=lambda fb: rospy.loginfo('phase -> %s', fb.current_phase))
    client.wait_for_result()
    result = client.get_result()
    rospy.loginfo('=== Task complete: success=%s message=%s ===', result.success, result.message)
    sys.exit(0 if result.success else 1)


if __name__ == '__main__':
    main()
