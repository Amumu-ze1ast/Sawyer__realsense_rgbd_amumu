#!/usr/bin/env python3

import rospy
import numpy as np
from spatialmath import SE3
import roboticstoolbox as rtb
from intera_core_msgs.msg import JointCommand

def publish_ik_trajectory(target_pose):
    rospy.init_node('sawyer_trajectory_publisher', anonymous=True)
    pub = rospy.Publisher('/robot/limb/right/joint_command', JointCommand, queue_size=10)
    rospy.sleep(1.0)

    # Load Panda model
    sawyer = rtb.models.URDF.sawyer()

    # Solve IK
    ik_solution = sawyer.ikine_LM(target_pose)

    if not ik_solution.success:
        rospy.logerr("Inverse Kinematics failed!")
        return

    joint_positions = ik_solution.q
    rospy.loginfo("IK Joint Solution:")
    for i, pos in enumerate(joint_positions):
        rospy.loginfo(f"panda_joint{i+1}: {round(pos, 4)}")

    # Publish trajectory
    # traj_msg = JointCommand()
    
    # traj_msg.mode = 1
    # traj_msg.names = ['right_j0','right_j1', 'right_j2', 'right_j3', 'right_j4', 'right_j5', 'right_j6']
    # traj_msg.position = joint_positions
    # traj_msg.velocity = [0.0]
    # traj_msg.acceleration = [0.0] 
    # traj_msg.effort = [0.0]
    
    # pub.publish(traj_msg)

if __name__ == '__main__':
    # Example: Desired end-effector pose (position + orientation)
    # Position (meters): x, y, z
    # Orientation (RPY): 180° about x → SE3.RPY([pi, 0, 0])
    target_pose = SE3(0.5, 0.2, 0.8) * SE3.RPY([0, 0, 0])  # End-effector pose in SE(3)

    try:
        publish_ik_trajectory(target_pose)
    except rospy.ROSInterruptException:
        pass