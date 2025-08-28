#!/usr/bin/env python3

import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point


def publish_line():
    rospy.init_node('line_drawer', anonymous=True)
    pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)

    


def publish_two_red_points(points_xyz):
    rospy.init_node('two_red_points_marker', anonymous=True)
    pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)

    marker1 = Marker()
    marker1.header.frame_id = "world"
    marker1.ns = "multi_point"
    marker1.id = 0
    marker1.type = Marker.SPHERE_LIST  # <--- To support multiple points
    marker1.action = Marker.ADD

    marker1.scale.x = 0.05
    marker1.scale.y = 0.05
    marker1.scale.z = 0.05

    marker1.color.a = 1.0  # Fully visible
    marker1.color.r = 1.0  # Red
    marker1.color.g = 0.0
    marker1.color.b = 0.0

    # Add all points
    for x, y, z in points_xyz:
        pt = Point(x=x, y=y, z=z)
        marker1.points.append(pt)

    # Line drawing
    marker2 = Marker()
    marker2.header.frame_id = "world"
    marker2.type = Marker.LINE_STRIP  # <--- To support multiple points
    marker2.action = Marker.ADD

    marker2.scale.x = 0.005
    marker2.color.a = 1.0  # Fully visible
    marker2.color.r = 1.0  # Red
    marker2.color.g = 0.0
    marker2.color.b = 0.0

    # Define two points
    point1 = Point(-0.5, 0.0, 0.8)
    point2 = Point(-0.5, 0.4, 0.8)


    marker2.points.append(point1)
    marker2.points.append(point2)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        marker1.header.stamp = rospy.Time.now()
        marker2.header.stamp = rospy.Time.now()
        pub.publish(marker1)
        pub.publish(marker2)
        rospy.loginfo_once(f"Published {len(points_xyz)} red points")
        rate.sleep()

if __name__ == '__main__':
    try:
        # ✅ List of two points
        two_points = [
            (-0.5, 0.0, 0.8),
            (-0.5, 0.4, 0.8)
            
        ]
        publish_two_red_points(two_points)
    except rospy.ROSInterruptException:
        pass