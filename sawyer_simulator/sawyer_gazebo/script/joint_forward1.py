#!/usr/bin/env python3

import rospy
import numpy as np
from intera_core_msgs.msg import JointCommand
from sensor_msgs.msg import JointState
import matplotlib.pyplot as plt
# import roboticstoolbox as rtb

joint_names = ['right_j0','right_j1', 'right_j2', 'right_j3', 'right_j4', 'right_j5', 'right_j6']
# start_pos = np.array([2.9842, 0.3272, 0.2816, -1.997, -1.8439, -0.2832, 0.7116]) # pose go

start_pos = np.array([1.4082, 0.1089, 1.7758, 0.2171, -0.0659, -0.1086, 0.039]) # pose go




def publish_to_start(pub, joint_names, start_pos):
    traj_msg = JointCommand()
    
    traj_msg.mode = 1
    traj_msg.names = joint_names
    traj_msg.position = start_pos
    traj_msg.velocity = [0.0]
    traj_msg.acceleration = [0.0] 
    traj_msg.effort = [0.0]
    
    # rospy.loginfo("Publishing trajectory to move sawyer")
    pub.publish(traj_msg)

# Read joint states from /effort_joint_trajectory_controller/state
def state_callback(msg):
    # rospy.loginfo("Reading from /robot/joint_states")

    # print("")
    # print("In radians")
    # for name, pos in zip(msg.name, msg.position):
    #     print(f"{name}: {round(pos, 4)}")

    acutal_array = np.array(msg.position)
    desired_array = start_pos

    actual_round = np.round(acutal_array[3:], 4)
    desired_round = np.round(desired_array, 4)
    error_round = np.round(actual_round - desired_round, 4)
    
    actual_list = actual_round.tolist()
    desired_list = desired_round.tolist()
    error_list = error_round.tolist()
    
    print("")
    print("Desired: ", desired_list)
    print(" Actual: ", actual_list)
    print("")
    print("  Error: ", error_list)

    # print("")
    # print("In degrees")
    # for name, pos in zip(msg.name, msg.position):
    #     print(f"{name}: {round(np.rad2deg(pos), 4)}")

    rospy.signal_shutdown("Done reading actual joint state")

def read_joint_states():
    rospy.Subscriber('/robot/joint_states', JointState, state_callback)
    rospy.loginfo("Waiting for controller state...")
    rospy.spin() 

def plot_robot(start_pose):
    # Plot the robot
    panda= rtb.models.DH.Sawyer() 
    panda.plot(start_pose)
    plt.show(block=True)       

if __name__ == '__main__':
    rospy.init_node('sawyer_go_to_start_and_read') 
    pub = rospy.Publisher('/robot/limb/right/joint_command', JointCommand, queue_size=10)
    rospy.sleep(1.0)

    try:
        publish_to_start(pub, joint_names, start_pos)
        rospy.sleep(3.5)  # wait for motion to complete before reading
        read_joint_states()

    except rospy.ROSInterruptException:
        pass