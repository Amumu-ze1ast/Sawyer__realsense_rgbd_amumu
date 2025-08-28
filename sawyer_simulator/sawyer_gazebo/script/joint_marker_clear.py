#!/usr/bin/env python3
import rospy
from visualization_msgs.msg import Marker

def clear_all_markers():
    rospy.init_node('clear_rviz_markers', anonymous=True)
    pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)
    rospy.sleep(1.0)

    delete_marker = Marker()
    delete_marker.action = Marker.DELETEALL
    delete_marker.header.frame_id = "world"  # or your base frame
    delete_marker.header.stamp = rospy.Time.now()

    rospy.loginfo("Clearing all RViz markers...")
    pub.publish(delete_marker)
    rospy.sleep(1.0)

if __name__ == '__main__':
    try:
        clear_all_markers()
    except rospy.ROSInterruptException:
        pass