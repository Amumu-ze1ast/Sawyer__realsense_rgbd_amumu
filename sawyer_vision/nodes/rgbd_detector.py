#!/usr/bin/env python3
import rospy
import numpy as np
import cv2
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
import message_filters

class RGBDDetector:
    def __init__(self):
        self.bridge = CvBridge()
        self.fx = self.fy = self.cx = self.cy = None   # filled from CameraInfo

        # Topics from your Gazebo D435 plugin
        rgb_topic   = rospy.get_param("~rgb_topic",   "/camera/color/image_raw")
        depth_topic = rospy.get_param("~depth_topic", "/camera/depth/image_raw")
        info_topic  = rospy.get_param("~info_topic",  "/camera/color/camera_info")

        self.info_sub = rospy.Subscriber(info_topic, CameraInfo, self.info_cb, queue_size=1)

        self.rgb_sub   = message_filters.Subscriber(rgb_topic, Image)
        self.depth_sub = message_filters.Subscriber(depth_topic, Image)
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [self.rgb_sub, self.depth_sub], queue_size=10, slop=0.05)
        self.sync.registerCallback(self.image_cb)

        # HSV thresholds (tune quickly in Gazebo; default looks for a bluish cube)
        self.h_low  = rospy.get_param("~h_low",  95)
        self.s_low  = rospy.get_param("~s_low",  80)
        self.v_low  = rospy.get_param("~v_low",  60)
        self.h_high = rospy.get_param("~h_high", 135)
        self.s_high = rospy.get_param("~s_high", 255)
        self.v_high = rospy.get_param("~v_high", 255)

        rospy.loginfo("RGBDDetector ready.")

    def info_cb(self, msg):
        # Intrinsics for Step 2 (3D) — we capture them now
        K = msg.K
        self.fx, self.fy = K[0], K[4]
        self.cx, self.cy = K[2], K[5]

    def image_cb(self, rgb_msg, depth_msg):
        # Convert RGB
        frame = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")

        # Convert depth to float meters
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="passthrough")
        if depth.dtype == np.uint16:
            depth = depth.astype(np.float32) / 1000.0  # mm -> m
        elif depth.dtype == np.float32:
            pass  # already meters
        else:
            depth = depth.astype(np.float32)

        # Simple color threshold in HSV (bluish by default)
        hsv  = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv,
                           (self.h_low, self.s_low, self.v_low),
                           (self.h_high, self.s_high, self.v_high))
        mask = cv2.medianBlur(mask, 5)

        # Find largest blob
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            c = max(contours, key=cv2.contourArea)
            M = cv2.moments(c)
            if M["m00"] > 10:
                u = int(M["m10"] / M["m00"])
                v = int(M["m01"] / M["m00"])

                # Depth around the centroid (median 5×5 window for robustness)
                h, w = depth.shape
                u0, v0 = np.clip(u-2, 0, w-1), np.clip(v-2, 0, h-1)
                u1, v1 = np.clip(u+3, 0, w),   np.clip(v+3, 0, h)
                z = float(np.nanmedian(depth[v0:v1, u0:u1]))

                # Draw & print
                cv2.circle(frame, (u, v), 6, (0, 255, 0), 2)
                cv2.putText(frame, f"u,v=({u},{v})  z={z:.3f}m",
                            (u+8, v-8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)

                rospy.loginfo_throttle(0.5, f"Detection: pixel=({u},{v}), depth={z:.3f} m")
        else:
            cv2.putText(frame, "No detection", (20, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,0,255), 2)

        # Show live views (close window to stop node)
        vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        stacked = np.hstack([frame, vis])
        cv2.imshow("RGB (left) + mask (right)", stacked)
        cv2.waitKey(1)

def main():
    rospy.init_node("rgbd_detector")
    RGBDDetector()
    rospy.spin()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
