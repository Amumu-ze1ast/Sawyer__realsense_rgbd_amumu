#!/usr/bin/env python3

import rospy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def publish_two_red_points(points_xyz):
    rospy.init_node('two_red_points_marker', anonymous=True)
    pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)

    marker = Marker()
    marker.header.frame_id = "world"
    marker.ns = "multi_point"
    marker.id = 0
    marker.type = Marker.SPHERE_LIST  # <--- To support multiple points
    marker.action = Marker.ADD

    marker.scale.x = 0.05
    marker.scale.y = 0.05
    marker.scale.z = 0.05

    marker.color.a = 1.0  # Fully visible
    marker.color.r = 0.0  
    marker.color.g = 1.0  # Green
    marker.color.b = 0.0  

    # Add all points
    for x, y, z in points_xyz:
        pt = Point(x=x, y=y, z=z)
        marker.points.append(pt)

    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        marker.header.stamp = rospy.Time.now()
        pub.publish(marker)
        rospy.loginfo_once(f"Published {len(points_xyz)} red points")
        rate.sleep()

if __name__ == '__main__':
    try:
        # ✅ List of two points
        two_points = [
            # (0.08651261, 1.66905049, 0.07603083),
            # (-0.20992363,  1.66964929,  0.11771054),
            (-0.208, 1.670, 0.117),
            (0.092, 1.675, 0.113),
            
        ]
        publish_two_red_points(two_points)
    except rospy.ROSInterruptException:
        pass