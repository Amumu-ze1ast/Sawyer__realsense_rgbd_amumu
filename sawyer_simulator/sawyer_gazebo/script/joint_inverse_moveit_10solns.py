#!/usr/bin/env python3
import sys
import rospy
import math
import numpy as np
import moveit_commander
import geometry_msgs.msg
from tf.transformations import quaternion_from_euler

GROUP_NAME = "right_arm"

def moveit_ik_to_pose(group, x, y, z, roll, pitch, yaw):
    # Create pose target
    pose_target = geometry_msgs.msg.Pose()
    pose_target.position.x = x
    pose_target.position.y = y
    pose_target.position.z = z

    # Convert RPY to quaternion
    qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)
    pose_target.orientation.x = qx
    pose_target.orientation.y = qy
    pose_target.orientation.z = qz
    pose_target.orientation.w = qw

    group.set_pose_target(pose_target)
    group.set_goal_orientation_tolerance(0.01)

    # Handle both old/new MoveIt return formats
    plan_out = group.plan()
    if isinstance(plan_out, tuple):
        plan = plan_out[1]  # (success, plan, time, error_code)
    else:
        plan = plan_out

    if plan and len(plan.joint_trajectory.points) > 0:
        joint_values = plan.joint_trajectory.points[-1].positions
        joint_values_array = np.array(joint_values)
        joint_values_round = np.round(joint_values_array, 4)
        print("IK Joint Solution:", joint_values_round.tolist())
    else:
        print("Planning failed or returned no trajectory")

    group.clear_pose_targets()

if __name__ == '__main__':
    rospy.init_node('sawyer_moveit_ik_node', anonymous=True)
    moveit_commander.roscpp_initialize(sys.argv)

    group = moveit_commander.MoveGroupCommander(GROUP_NAME)

    # Example pose (roll=0, pitch=pi/2, yaw=0)
    target_pose = (-0.5, 0.0, 0.8, 0, 0, 0)

    print(f"Getting IK solutions for pose: {target_pose}")
    for i in range(10):
        print(f"Attempt {i+1}:")
        moveit_ik_to_pose(group, *target_pose)

    moveit_commander.roscpp_shutdown()