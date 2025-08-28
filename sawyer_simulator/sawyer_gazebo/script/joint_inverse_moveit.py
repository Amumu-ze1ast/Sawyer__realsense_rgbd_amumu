#!/usr/bin/env python3

import sys
import rospy
import math
import moveit_commander
import geometry_msgs.msg
from tf.transformations import quaternion_from_euler
from sensor_msgs.msg import JointState
import numpy as np

def moveit_ik_to_pose(x, y, z, roll, pitch, yaw):
    moveit_commander.roscpp_initialize(sys.argv)

    group = moveit_commander.MoveGroupCommander("right_arm")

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

    plan= group.plan()[1]

    if plan and len(plan.joint_trajectory.points) > 0:
        # Extract the joint values from the first trajectory point
        joint_values = plan.joint_trajectory.points[-1].positions

        joint_values_array = np.array(joint_values)
        joint_values_round = np.round(joint_values_array, 4)
        joint_values = joint_values_round.tolist()
        print("IK Joint Solution:", joint_values)

    else:
        print("Planning failed or returned no trajectory")

    # success = group.go(wait=True)
    # if success:
    #     rospy.loginfo("Motion succeeded!")
    # else:
    #     rospy.logwarn("Motion failed!")

    group.stop()
    group.clear_pose_targets()
    moveit_commander.roscpp_shutdown()


# Read joint states from /robot/joint_states
def state_callback(msg):
    rospy.loginfo("Reading from /robot/joint_states")
    for name, pos in zip(msg.name, msg.position):
        print(f"{name}: {round(pos, 4)}")
    rospy.signal_shutdown("Done reading actual joint state")

def read_joint_states():
    rospy.Subscriber('/robot/joint_states', JointState, state_callback)
    rospy.loginfo("Waiting for controller state...")
    rospy.spin()       


if __name__ == '__main__':

    rospy.init_node('sawyer_moveit_ik_node', anonymous=True)

    # Example: roll=0, pitch=pi/2, yaw=0
    moveit_ik_to_pose(-0.5, 0.0, 0.8, 0, 0, 0) 
    # read_joint_states()