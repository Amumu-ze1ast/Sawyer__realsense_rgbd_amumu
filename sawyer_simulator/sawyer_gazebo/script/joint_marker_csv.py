#!/usr/bin/env python3

import rospy
import csv
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point

def load_xyz_from_csv(filepath):
    points = []
    with open(filepath, 'r') as csvfile:
        reader = csv.reader(csvfile)
        for i, row in enumerate(reader):
            try:
                x = float(row[0])
                y = float(row[1])
                z = float(row[2])
                points.append((x, y, z))
            except (IndexError, ValueError):
                rospy.logwarn(f"Invalid data on row {i+1}, skipping.")
    return points

def publish_markers(points_xyz, frame_id='base'):
    rospy.init_node('csv_xyz_marker_publisher', anonymous=True)
    marker_pub = rospy.Publisher('/visualization_marker', Marker, queue_size=10)
    rospy.sleep(1.0)

    marker = Marker()
    marker.header.frame_id = frame_id
    marker.ns = "csv_points"
    marker.id = 0
    marker.type = Marker.SPHERE_LIST
    marker.action = Marker.ADD
    marker.scale.x = 0.02
    marker.scale.y = 0.02
    marker.scale.z = 0.02
    marker.color.r = 1.0
    marker.color.g = 0.0
    marker.color.b = 0.0
    marker.color.a = 1.0
    marker.pose.orientation.w = 1.0  # Identity quaternion

    for i, (x, y, z) in enumerate(points_xyz):
        pt = Point(x=x, y=y, z=z)
        marker.points.append(pt)
        print(f"Point {i+1}: x={x:.3f}, y={y:.3f}, z={z:.3f}")

    rate = rospy.Rate(1)
    while not rospy.is_shutdown():
        marker.header.stamp = rospy.Time.now()
        marker_pub.publish(marker)
        rate.sleep()

if __name__ == '__main__':
    try:
        csv_path = 'sawyer_tf_log1.csv'  # Update to correct path
        points = load_xyz_from_csv(csv_path)
        if points:
            publish_markers(points)
    except rospy.ROSInterruptException:
        pass