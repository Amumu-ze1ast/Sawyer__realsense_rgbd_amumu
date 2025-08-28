#!/usr/bin/env python3
import rospy
import numpy as np
from intera_core_msgs.msg import JointCommand
from sensor_msgs.msg import JointState
import math

# ---- config ----
JOINT_NAMES = ['right_j0','right_j1','right_j2','right_j3','right_j4','right_j5','right_j6']
POSES = [
    np.array([1.9244, -0.1213, -1.3567, -2.6205, -1.3326, 1.5676, 0.3215]),
    np.array([2.4668, -0.9698, -0.4185, 1.4239, 0.2557, -1.9762, -0.2648]),
    # add more poses here...
]
SLEEP_AFTER_CMD = 0.011          # seconds to let motion settle
TOLERANCE = 0.01                # rad, L2 norm
MAX_RETRIES = 0                 # per pose

def publish_joint_position(pub, joint_names, q):
    msg = JointCommand()
    msg.mode = JointCommand.POSITION_MODE   # == 1
    msg.names = joint_names
    msg.position = q.tolist() if isinstance(q, np.ndarray) else list(q)
    # leave velocity/accel/effort empty for position mode
    pub.publish(msg)

def read_arm_joints(timeout=5.0):
    """Return numpy array of the 7 arm joints from /robot/joint_states."""
    js = rospy.wait_for_message('/robot/joint_states', JointState, timeout=timeout)
    a = np.array(js.position)
    # Sawyer joint_states typically: [head_pan, r_gripper_l, r_gripper_r, right_j0..right_j6]
    # So slice 3:10 to get the 7 arm joints.
    arm = a[3:10]
    if arm.shape[0] != 7:
        # Fallback: try to match order by names if slice is wrong in your setup
        name_to_pos = {n:p for n,p in zip(js.name, js.position)}
        arm = np.array([name_to_pos[n] for n in JOINT_NAMES])
    return arm

def move_and_check(pub, q_des):
    """Send q_des, wait, read joints, print error, and retry if needed."""
    for attempt in range(1, MAX_RETRIES + 2):  # first try + retries
        publish_joint_position(pub, JOINT_NAMES, q_des)
        rospy.sleep(SLEEP_AFTER_CMD)

        try:
            q_act = read_arm_joints(timeout=5.0)
        except rospy.ROSException:
            rospy.logwarn("Timed out waiting for /robot/joint_states")
            continue

        q_act_r = np.round(q_act, 4)
        q_des_r = np.round(q_des, 4)
        err = np.round(q_act_r - q_des_r, 4)
        err_norm = float(np.linalg.norm(q_act - q_des))

        print("\n--- Check (attempt {}/{} ) ---".format(attempt, 1 + MAX_RETRIES))
        print("Desired:", q_des_r.tolist())
        print("Actual :", q_act_r.tolist())
        print("Error  :", err.tolist(), "  ||e|| = {:.4f} rad".format(err_norm))

        if err_norm <= TOLERANCE:
            print("✅ Reached within tolerance.")
            return True
        else:
            print("❌ Not within tolerance; {} retry(s) left."
                  .format(max(0, (1 + MAX_RETRIES) - attempt)))
    return False

def main():
    rospy.init_node('sawyer_multi_pose_runner')
    pub = rospy.Publisher('/robot/limb/right/joint_command', JointCommand, queue_size=10)
    rospy.sleep(1.0)

    try:
        for i, pose in enumerate(POSES, 1):
            print("\n================ Pose {} of {} ================".format(i, len(POSES)))
            ok = move_and_check(pub, pose)
            if not ok:
                rospy.logwarn("Pose {} not reached within tolerance after retries.".format(i))
            # Optional pause between poses
            rospy.sleep(1.0)

        print("\nAll poses processed.")
    except rospy.ROSInterruptException:
        pass

if __name__ == '__main__':
    main()