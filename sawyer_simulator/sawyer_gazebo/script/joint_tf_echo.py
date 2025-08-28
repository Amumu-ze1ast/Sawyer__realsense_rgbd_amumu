#!/usr/bin/env python3

import rospy
import tf
import os
from datetime import datetime

def log_tf_to_file(parent_frame, child_frame, rate_hz=10, duration_sec=10, output_file="sawyer_tf_log1.csv"):
    rospy.init_node('tf_logger', anonymous=True)
    listener = tf.TransformListener()
    rate = rospy.Rate(rate_hz)

    # Wait for the TF transform to become available
    listener.waitForTransform(parent_frame, child_frame, rospy.Time(), rospy.Duration(5.0))

    log_path = os.path.expanduser(output_file)
    with open(log_path, 'w') as file:
        #file.write(f"# TF Log from {parent_frame} to {child_frame}\n")
        #file.write("# timestamp, x, y, z, qx, qy, qz, qw\n")

        start_time = rospy.Time.now()
        while not rospy.is_shutdown():
            try:
                now = rospy.Time.now()
                (trans, rot) = listener.lookupTransform(parent_frame, child_frame, rospy.Time(0))

                timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
                file.write(f"{trans[0]:.6f}, {trans[1]:.6f}, {trans[2]:.6f}\n")
                rospy.loginfo(f"Translation: x={trans[0]:.3f}, y={trans[1]:.3f}, z={trans[2]:.3f}")
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                rospy.logwarn("TF lookup failed.")

            if (rospy.Time.now() - start_time).to_sec() > duration_sec:
                break

            rate.sleep()

    rospy.loginfo(f"TF data saved to: {log_path}")

if __name__ == '__main__':
    try:
        log_tf_to_file('right_arm_base_link', 'right_gripper_tip', rate_hz=10, duration_sec=45)
    except rospy.ROSInterruptException:
        pass