#!/usr/bin/env python3
import sys
import math
import rospy
import numpy as np
import moveit_commander
import geometry_msgs.msg
from tf.transformations import quaternion_from_euler
from moveit_msgs.msg import RobotTrajectory

# =========================
# User knobs
# =========================
GROUP_NAME = "right_arm"
VEL_SCALE  = 0.3    # 0.0–1.0   (lower = slower)
ACC_SCALE  = 0.2    # 0.0–1.0
PLAN_TIME  = 5.0    # seconds allowed for planning
POS_TOL    = 0.005  # meters
ORIENT_TOL = 0.01   # radians
STOP_ON_FAIL = True
PAUSE_BETWEEN = 0.2 # seconds between poses

# =========================
# Helpers
# =========================
def make_pose(x, y, z, roll, pitch, yaw):
    p = geometry_msgs.msg.Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    qx, qy, qz, qw = quaternion_from_euler(float(roll), float(pitch), float(yaw))
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw
    return p

def plan_only(group, pose):
    """
    Call MoveIt to plan to 'pose'. Handles both old and new plan() return types.
    Returns (success_flag: bool, traj: RobotTrajectory or None)
    """
    group.set_pose_target(pose)
    out = group.plan()
    group.clear_pose_targets()

    # Newer MoveIt often returns (success, plan, planning_time, error_code)
    if isinstance(out, tuple):
        success_flag, traj = out[0], out[1]
        if not success_flag or not isinstance(traj, RobotTrajectory):
            return False, None
        return True, traj

    # Older MoveIt returns RobotTrajectory directly
    if isinstance(out, RobotTrajectory):
        return True, out

    return False, None

def print_last_joint_point(traj):
    if not traj or not traj.joint_trajectory.points:
        return
    q = traj.joint_trajectory.points[-1].positions
    q_round = np.round(np.array(q), 4).tolist()
    print("IK Joint Solution (last point):")
    print("IK Joint Solution:", q_round)

def exec_plan(group, traj):
    if not traj or not traj.joint_trajectory.points:
        rospy.logwarn("Empty trajectory; skipping execution.")
        return False
    ok = group.execute(traj, wait=True)
    group.stop()
    return bool(ok)

def move_seq_to_poses(group, poses):
    """
    poses: list[geometry_msgs/Pose]
    Returns True if all executed (or STOP_ON_FAIL=False), else False
    """
    for i, pose in enumerate(poses, 1):
        rospy.loginfo(f"[{i}/{len(poses)}] Planning...")
        group.set_start_state_to_current_state()
        success, traj = plan_only(group, pose)
        if not success or not traj or not traj.joint_trajectory.points:
            rospy.logwarn(f"[{i}] Planning failed.")
            if STOP_ON_FAIL: return False
            else: continue

        print_last_joint_point(traj)

        rospy.loginfo(f"[{i}/{len(poses)}] Executing...")
        if not exec_plan(group, traj):
            rospy.logwarn(f"[{i}] Execution failed.")
            if STOP_ON_FAIL: return False
        rospy.sleep(PAUSE_BETWEEN)
    return True

# =========================
# Main
# =========================
def main():
    rospy.init_node('sawyer_moveit_ik_multi', anonymous=True)
    moveit_commander.roscpp_initialize(sys.argv)
    group = moveit_commander.MoveGroupCommander(GROUP_NAME)

    # Tolerances & timing
    group.set_planning_time(PLAN_TIME)
    group.set_goal_position_tolerance(POS_TOL)
    group.set_goal_orientation_tolerance(ORIENT_TOL)
    group.set_max_velocity_scaling_factor(VEL_SCALE)
    group.set_max_acceleration_scaling_factor(ACC_SCALE)

    # ----- define as many poses as you want (x,y,z,r,p,y in meters/radians)
    poses = [
        make_pose(-0.50,  0.00, 0.80, 0.0, 0.0, 0.0),
        make_pose(-0.50,  0.40, 0.80, 0.0, 0.0, 0.0),
        # add more...
    ]

    ok = move_seq_to_poses(group, poses)
    if ok:
        rospy.loginfo("✅ All poses processed.")
    else:
        rospy.logwarn("❌ Sequence ended early due to a failure.")

    moveit_commander.roscpp_shutdown()

if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass