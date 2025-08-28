#!/usr/bin/env python3
import numpy as np
import roboticstoolbox as rtb
from roboticstoolbox import DHLink, DHRobot
import matplotlib.pyplot as plt
from spatialmath import SE3

def rpy_to_dh(translation, rpy):
    """
    Convert a transform (translation and RPY) into DH-like parameters.
    This assumes Z-axis joint rotation and X-axis link offset convention.
    
    Returns approximate:
        a (link length), alpha (link twist), d (link offset), theta (joint angle)
    """
    x, y, z = translation
    roll, pitch, yaw = rpy  # RPY in radians

    a = np.sqrt(x**2 + y**2)     # Link length (X projection)
    d = z                        # Link offset along Z
    alpha = roll                # Twist (angle between Z axes)
    theta = yaw                 # Joint angle around Z

    return a, alpha, d, theta

def build_dh_table(joint_names, translations, rotations_rpy):
    """
    Build and print DH table from joint names and their corresponding TF transforms.
    """
    print(f"{'Joint':<15} {'a (m)':<10} {'alpha (rad)':<15} {'d (m)':<10} {'theta (rad)':<15}")
    print("-" * 65)

    dh_params_list = [] # Initialize empty list
    for i, name in enumerate(joint_names):
        a, alpha, d, theta = rpy_to_dh(translations[i], rotations_rpy[i])

        # Save to list: each row is [name, a, alpha, d, theta]
        dh_params_list.append([a, alpha, d, theta])

        print(f"{name:<15} {a:<10.4f} {alpha:<15.4f} {d:<10.4f} {theta:<15.4f}")

    array = np.array(dh_params_list, dtype=float)

    a_dh = array[:,0]
    alpha_dh = array[:,1]
    d_dh = array[:,2]
    theta_dh = array[:,3]
    
    # Define 7 links (revolute joints)
    L1 = DHLink(theta=0, d=d_dh[0], a=a_dh[0], alpha= np.pi/2, joint_type='R')
    L2 = DHLink(theta=0, d=d_dh[1], a=a_dh[1], alpha= np.pi/2, joint_type='R')
    L3 = DHLink(theta=0, d=d_dh[2], a=a_dh[2], alpha=-np.pi/2, joint_type='R')
    L4 = DHLink(theta=0, d=d_dh[3], a=a_dh[3], alpha= np.pi/2, joint_type='R')
    L5 = DHLink(theta=0, d=d_dh[4], a=a_dh[4], alpha=-np.pi/2, joint_type='R')
    L6 = DHLink(theta=0, d=d_dh[5], a=a_dh[5], alpha=-np.pi/2, joint_type='R')
    L7 = DHLink(theta=0, d=d_dh[6], a=a_dh[6], alpha= 0.00000, joint_type='R')

    robot = DHRobot([L1, L2, L3, L4, L5, L6, L7], name='Sawyer_DH')

    print(robot)

    # Define a zero configuration (all joints at 0 rad)
    qz = np.zeros(robot.n)
    qn = [2.36701836, -1.92850029,  2.88501073,  0.5987075,  -2.73437885,  2.49783539, -2.60762134]

    # Plot the robot
    robot.plot(qn)
    plt.show(block=True)


    # Example: Target pose at (x=0.4, y=0.2, z=0.5) with no rotation
    target_pose = SE3(0.4, 0.2, 0.5)  # You can add orientation too

    solution = robot.ikine_LM(target_pose)

    if solution.success:
        print("IK Solution found!")
        print("Joint angles (rad):", solution.q)
        print("Joint angles (deg):", np.degrees(solution.q))
    else:
        print("IK failed.")

        robot.plot(solution.q)

if __name__ == "__main__":
    # Example: load your robot if needed (optional)
    robot = rtb.models.URDF.Panda()  # or rtb.models.URDF.URDF(filename='path_to_urdf.urdf')

    # Define your joint names (match the TF order)
    joint_names = [
        'right_j0','right_j1', 'right_j2', 'right_j3', 'right_j4', 'right_j5', 'right_j6'
    ]
    # Fill in the translations and RPYs from tf_echo or known URDF values
    # NOTE: replace with your actual frame-to-frame values
    translations = [
        (0.081, 0.050, 0.237),
        (0.000, -0.140, 0.142),
        (0.000, -0.042, 0.260),
        (0.000, -0.125, -0.127),
        (0.000, 0.031, 0.275),
        (0.000, -0.110, 0.105),
        (0.000, 0.000, 0.025)
    ]
    # RPY rotations (in radians) – typically from tf_echo or robot description
    rotations_rpy = [
        (1.571, 0.349, 3.142),
        (1.571, -0.005, 0.000),
        (-1.571, 0.244, 0.000),
        (1.571, 0.068, -0.000),
        (-1.571, -0.086, -0.000),
        (-1.571, -0.153, -3.142),
        (0.000, -0.000, 1.571)
    ]

    build_dh_table(joint_names, translations, rotations_rpy)