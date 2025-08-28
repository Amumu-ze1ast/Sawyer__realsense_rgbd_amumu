#!/usr/bin/env python3

import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def publish_red_point(x, y, z):
    rospy.init_node('red_point_marker', anonymous=True)
    pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)

    marker = Marker()
    marker.header.frame_id = "base"  # 
    marker.header.stamp = rospy.Time.now()
    marker.ns = "simple_point"
    marker.id = 0
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD

    marker.pose.position.x = x
    marker.pose.position.y = y
    marker.pose.position.z = z
    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = 0.0
    marker.pose.orientation.w = 1.0

    marker.scale.x = 0.05  # Size of the point
    marker.scale.y = 0.05
    marker.scale.z = 0.05

    marker.color.a = 1.0  # Fully visible
    marker.color.r = 1.0  # Red
    marker.color.g = 0.0
    marker.color.b = 0.0

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        marker.header.stamp = rospy.Time.now()
        pub.publish(marker)
        rospy.loginfo_once(f"Published red point at: x={x}, y={y}, z={z}")
        rate.sleep()

if __name__ == '__main__':
    try:
        # ✅ Set your desired XYZ point here:
        publish_red_point(-0.5, 0.2, 0.8) #0.307, -0.000, 0.590
    except rospy.ROSInterruptException:
        pass