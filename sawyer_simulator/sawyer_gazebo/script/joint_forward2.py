#!/usr/bin/env python3

import rospy
import numpy as np
from intera_core_msgs.msg import JointCommand
from sensor_msgs.msg import JointState
import matplotlib.pyplot as plt
import roboticstoolbox as rtb

TOLERANCE = 0.01  # radians

joint_names = ['right_j0','right_j1', 'right_j2', 'right_j3', 'right_j4', 'right_j5', 'right_j6']
start_pos = np.array([2.9842, 0.3272, 0.2816, -1.997, -1.8439, -0.2832, 0.7116])

actual_joint_values = None

def publish_to_start(pub, joint_names, start_pos):
    traj_msg = JointCommand()
    traj_msg.mode = 1
    traj_msg.names = joint_names
    traj_msg.position = start_pos.tolist()
    traj_msg.velocity = [0.0]
    traj_msg.acceleration = [0.0]
    traj_msg.effort = [0.0]
    pub.publish(traj_msg)

def state_callback(msg):
    global actual_joint_values
    actual_joint_values = np.array(msg.position)

def read_joint_states():
    global actual_joint_values
    actual_joint_values = None
    sub = rospy.Subscriber('/robot/joint_states', JointState, state_callback)
    rospy.loginfo("Waiting for joint states...")
    timeout = rospy.Time.now() + rospy.Duration(5.0)
    rate = rospy.Rate(10)
    while not rospy.is_shutdown() and rospy.Time.now() < timeout and actual_joint_values is None:
        rate.sleep()
    sub.unregister()

def check_error_and_log(desired_array, actual_array):
    actual_rounded = np.round(actual_array, 4)
    desired_rounded = np.round(desired_array, 4)
    error_rounded = np.round(actual_rounded - desired_rounded, 4)

    print("\nDesired:", desired_rounded.tolist())
    print("Actual :", actual_rounded.tolist())
    print("Error  :", error_rounded.tolist())

    error_norm = np.linalg.norm(error_rounded)
    if error_norm <= TOLERANCE:
        print("✅ Target joint position reached within tolerance.")
        return True
    else:
        print("❌ Target not reached. Retrying...")
        return False

def plot_robot(start_pose):
    panda = rtb.models.DH.Sawyer()
    panda.plot(start_pose)
    plt.show(block=True)

if __name__ == '__main__':
    rospy.init_node('sawyer_go_to_start_and_read')
    pub = rospy.Publisher('/robot/limb/right/joint_command', JointCommand, queue_size=10)
    rospy.sleep(1.0)

    try:
        success = False
        for attempt in range(2):  # Try max 2 times
            print(f"\n--- Attempt {attempt+1} ---")
            publish_to_start(pub, joint_names, start_pos)
            rospy.sleep(3.5)
            read_joint_states()

            # Only check last 7 joints for comparison
            if actual_joint_values is not None:
                success = check_error_and_log(start_pos, actual_joint_values[3:])
            else:
                print("❌ Failed to read joint states.")
                break

            if success:
                break

        # Uncomment this to visualize in 3D
        # if success:
        #     plot_robot(start_pos)

    except rospy.ROSInterruptException:
        pass