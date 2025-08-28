#!/usr/bin/env python3
import numpy as np

def rpy_to_matrix(roll, pitch, yaw):
    """Convert roll, pitch, yaw (radians) to a 3x3 rotation matrix.
    Rotation order applied is Rx(roll) → Ry(pitch) → Rz(yaw)."""
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(roll), -np.sin(roll)],
                   [0, np.sin(roll),  np.cos(roll)]])
    Ry = np.array([[ np.cos(pitch), 0, np.sin(pitch)],
                   [0, 1, 0],
                   [-np.sin(pitch), 0, np.cos(pitch)]])
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                   [np.sin(yaw),  np.cos(yaw), 0],
                   [0, 0, 1]])
    return Rz @ Ry @ Rx   # apply roll, then pitch, then yaw

# --- Example TF from camera → base ---
t   = np.array([-0.155, 0.981, 0.219])          # translation (meters)
rpy = np.array([-1.726, 0.069, -0.066])         # roll, pitch, yaw (radians)
R   = rpy_to_matrix(*rpy)

# --- Example points in camera frame ---
pt_cam = [
    np.array([-0.093, 0.001, 0.692]),
    np.array([ 0.205, 0.019, 0.714]),
]

# --- Transform each point: p_base = R * p_cam + t ---
pt_base = [R.dot(p) + t for p in pt_cam]

for idx, (pc, pb) in enumerate(zip(pt_cam, pt_base), start=1):
    print(f"Point {idx} in camera frame: {pc}")
    print(f"Point {idx} in base frame:   {pb}\n")
