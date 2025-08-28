#!/usr/bin/env python3
import rospy, cv2, numpy as np
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge
import message_filters
import sensor_msgs.point_cloud2 as pc2
import tf2_ros
import tf2_geometry_msgs  # noqa: F401

class HSVToBaseWithCloud:
    """
    Detect blobs in RGB (HSV), take their pixel centroids (u,v),
    fetch 3D from an organized PointCloud2 at (u,v), then TF to base.
    Composite debug image: [RGB+labels | depth colormap-ish from Z | mask]
    """
    def __init__(self):
        self.bridge = CvBridge()
        self.base_frame   = rospy.get_param("~base_frame", "base")
        self.rgb_topic    = rospy.get_param("~rgb_topic",   "/rgbd_camera/rgb/image_raw")
        self.cloud_topic  = rospy.get_param("~cloud_topic", "/rgbd_camera/rgb/points")
        # Optional: if you also want a depth-looking colormap panel, we’ll synthesize from cloud Z
        self.want_depth_panel = rospy.get_param("~depth_panel", True)

        # HSV ranges
        default_ranges = [
            [0, 27, 20, 104, 111, 98],      # band 1
            [18,107,  0, 180, 255,255],     # band 2
        ]
        self.ranges    = rospy.get_param("~ranges", default_ranges)
        self.min_area  = int(rospy.get_param("~min_area", 800))

        # TF2
        self.tfbuf = tf2_ros.Buffer()
        self.tfl   = tf2_ros.TransformListener(self.tfbuf)

        # Sync RGB + Cloud (both must be from same camera)
        sub_rgb   = message_filters.Subscriber(self.rgb_topic, Image)
        sub_cloud = message_filters.Subscriber(self.cloud_topic, PointCloud2)
        sync = message_filters.ApproximateTimeSynchronizer([sub_rgb, sub_cloud], queue_size=10, slop=0.2)
        sync.registerCallback(self.cb_rgb_cloud)

        self.pub_dbg     = rospy.Publisher("~debug_image", Image, queue_size=1)
        self.pub_cam_pt  = rospy.Publisher("~point_camera", PointStamped, queue_size=10)
        self.pub_base_pt = rospy.Publisher("~point_base",   PointStamped, queue_size=10)

        rospy.loginfo("Step: HSV->PointCloud->TF base\n  RGB: %s\n  Cloud: %s\n  base: %s",
                      self.rgb_topic, self.cloud_topic, self.base_frame)

    @staticmethod
    def _mask_from_ranges(hsv, ranges):
        m = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for hL,sL,vL,hH,sH,vH in ranges:
            m = cv2.bitwise_or(m, cv2.inRange(hsv, (hL,sL,vL), (hH,sH,vH)))
        m = cv2.medianBlur(m, 5)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN,
                             cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(3,3)))
        return m

    def _xyz_from_cloud_uv(self, cloud, u, v):
        """
        Get (x,y,z) at pixel (u,v) from organized PointCloud2.
        Returns (nan,nan,nan) if out of bounds or NaN.
        """
        if u < 0 or v < 0 or u >= cloud.width or v >= cloud.height:
            return (np.nan, np.nan, np.nan)

        # read_points with uvs is the simplest & robust way
        for p in pc2.read_points(cloud, field_names=("x","y","z"), skip_nans=False, uvs=[(int(u), int(v))]):
            x, y, z = p
            # p can be (nan,nan,nan) if no return there
            return (float(x), float(y), float(z))
        return (np.nan, np.nan, np.nan)

    def cb_rgb_cloud(self, rgb_msg, cloud_msg):
        # Convert RGB
        img = self.bridge.imgmsg_to_cv2(rgb_msg, "bgr8")
        H, W = img.shape[:2]

        # Sanity: cloud must be organized and same size as RGB
        if cloud_msg.width != W or cloud_msg.height != H:
            rospy.logwarn_throttle(2.0,
                "Cloud (%dx%d) and RGB (%dx%d) sizes differ; cannot sample at (u,v).",
                cloud_msg.width, cloud_msg.height, W, H)
            return

        # HSV mask
        hsv  = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = self._mask_from_ranges(hsv, self.ranges)

        # Find blobs
        vis = img.copy()
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cnts = [c for c in cnts if cv2.contourArea(c) >= self.min_area]
        cnts.sort(key=lambda c: cv2.boundingRect(c)[0])  # left->right

        # Optional "depth" panel from cloud z (for visualization only)
        if self.want_depth_panel:
            z_img = np.full((H,W), np.nan, dtype=np.float32)
            # sample a sparse grid for speed or fill from cloud fields (below is dense & slower)
            # Dense approach (fine for 640x480):
            pts = pc2.read_points(cloud_msg, field_names=("x","y","z"), skip_nans=False)
            arr = np.array(list(pts), dtype=np.float32).reshape(H, W, 3)
            z_img = arr[:,:,2]
            # Make a color map
            z_min, z_max = np.nanpercentile(z_img, 2), np.nanpercentile(z_img, 98)
            z_min = max(0.1, float(z_min)); z_max = max(z_min+1e-3, float(z_max))
            zn = (np.nan_to_num(z_img, nan=0.0) - z_min) / (z_max - z_min)
            zn = np.clip(zn, 0.0, 1.0)
            depth_color = cv2.applyColorMap((zn*255).astype(np.uint8), cv2.COLORMAP_TURBO)
        else:
            depth_color = np.zeros_like(img)

        # Process each contour
        for i, c in enumerate(cnts, 1):
            x,y,w,h = cv2.boundingRect(c)
            u, v = x + w//2, y + h//2

            # Draw box + center
            cv2.rectangle(vis, (x,y), (x+w,y+h), (0,255,0), 2)
            cv2.circle(vis, (u,v), 4, (0,0,255), -1)

            # 3D at (u,v) from cloud
            Xc, Yc, Zc = self._xyz_from_cloud_uv(cloud_msg, u, v)
            if np.isfinite(Zc):
                # Publish cam point
                pt_cam = PointStamped()
                pt_cam.header = cloud_msg.header  # frame is the cloud's frame
                pt_cam.point.x, pt_cam.point.y, pt_cam.point.z = Xc, Yc, Zc
                self.pub_cam_pt.publish(pt_cam)

                # Transform to base
                base_str = ""
                try:
                    pt_base = self.tfbuf.transform(pt_cam, self.base_frame, rospy.Duration(0.1))
                    bx, by, bz = pt_base.point.x, pt_base.point.y, pt_base.point.z
                    base_str = f" ({self.base_frame}) X={bx:.3f} Y={by:.3f} Z={bz:.3f}"
                    self.pub_base_pt.publish(pt_base)
                    rospy.loginfo("obj %d  cam:[%.3f %.3f %.3f]  base:[%.3f %.3f %.3f]",
                                  i, Xc,Yc,Zc, bx,by,bz)
                except Exception as e:
                    rospy.logwarn_throttle(1.0, "TF to %s failed: %s", self.base_frame, str(e))
                    rospy.loginfo("obj %d  cam:[%.3f %.3f %.3f]", i, Xc,Yc,Zc)

                # Overlay text (two lines)
                cv2.putText(vis, f"obj {i} (cam) X={Xc:.3f} Y={Yc:.3f} Z={Zc:.3f}",
                            (x, max(0, y-8)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,255,0), 2)
                if base_str:
                    cv2.putText(vis, base_str, (x, min(H-5, y+14)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 2)
            else:
                cv2.putText(vis, f"obj {i}  Z=nan", (x, max(0,y-8)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0,255,0), 2)

            # Also draw on the “depth” panel for context
            cv2.rectangle(depth_color, (x,y), (x+w,y+h), (0,255,0), 2)

        stacked = np.hstack((vis, depth_color))
        self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(stacked, "bgr8"))

if __name__ == "__main__":
    rospy.init_node("step7_hsv_cloud_to_base")
    HSVToBaseWithCloud()
    rospy.spin()
