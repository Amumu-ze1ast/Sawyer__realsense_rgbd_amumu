#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import JointState

def joint_state_callback(msg):
    rospy.loginfo("Joint names received from /robot/joint_states:")
    for name in msg.name:
        rospy.loginfo(name)
    rospy.signal_shutdown("Joint names printed")

def read_joint_names():
    rospy.init_node('read_joint_names_node', anonymous=True)
    rospy.Subscriber('/robot/joint_states', JointState, joint_state_callback)
    rospy.loginfo("Waiting for joint state messages...")
    rospy.spin()

if __name__ == '__main__':
    try:
        read_joint_names()
    except rospy.ROSInterruptException:
        pass