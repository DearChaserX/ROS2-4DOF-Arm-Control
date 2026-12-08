#!/usr/bin/env python3
import math
from typing import List, Optional, Tuple
import numpy as np

# Exact Lab 3 link dimensions (in metres) matching robotic_arm.urdf
BASE_HEIGHT = 0.071   # 7.1 cm
L1 = 0.100            # 10.0 cm
L2 = 0.128            # 12.8 cm
L3 = 0.070            # 7.0 cm
L4 = 0.110            # 11.0 cm (5.0 cm palm + 6.0 cm gripper fingers)

Z_SHOULDER = BASE_HEIGHT + L1  # 0.171 m above working plane
MAX_REACH = L2 + L3 + L4       # 0.308 m planar reach from shoulder joint

# URDF revolute joint limits (rad)
JOINT_LIMITS = [
    (-math.pi, math.pi),          # joint1 (Base Yaw)
    (-2.35619, 2.35619),          # joint2 (Shoulder Pitch)
    (-2.35619, 2.35619),          # joint3 (Elbow Pitch)
    (-2.35619, 2.35619),          # joint4 (Wrist Pitch)
]


def _rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([
        [c, -s, 0.0, 0.0],
        [s,  c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def _rot_y(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([
        [ c, 0.0, s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-s, 0.0, c, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def _trans(x: float, y: float, z: float) -> np.ndarray:
    return np.array([
        [1.0, 0.0, 0.0, x],
        [0.0, 1.0, 0.0, y],
        [0.0, 0.0, 1.0, z],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=float)


def forward_kinematics_matrix(joints: List[float]) -> np.ndarray:
    # Compute 4x4 homogeneous transform T_total = T_01 * T_12 * T_23 * T_34 * T_4E
    t1, t2, t3, t4 = joints[0], joints[1], joints[2], joints[3]

    T_01 = _trans(0.0, 0.0, BASE_HEIGHT) @ _rot_z(t1)
    T_12 = _trans(0.0, 0.0, L1) @ _rot_y(t2)
    T_23 = _trans(L2, 0.0, 0.0) @ _rot_y(t3)
    T_34 = _trans(L3, 0.0, 0.0) @ _rot_y(t4)
    T_4E = _trans(L4, 0.0, 0.0)

    return T_01 @ T_12 @ T_23 @ T_34 @ T_4E


def forward_kinematics(joints: List[float]) -> Tuple[float, float, float]:
    # Return 3D Cartesian coordinates (x, y, z) in metres of the end-effector tip
    T_total = forward_kinematics_matrix(joints)
    x = float(T_total[0, 3])
    y = float(T_total[1, 3])
    z = float(T_total[2, 3])
    return (x, y, z)


def _solve_2link_for_pitch(
    r: float, dz: float, phi_ee: float, elbow_up: bool = True
) -> Optional[Tuple[float, float, float]]:
    # Decompose wrist position (r_w, dz_w) and solve 2-link analytical IK for L2 and L3
    r_w = r - L4 * math.cos(phi_ee)
    dz_w = dz - L4 * math.sin(phi_ee)

    d_sq = r_w * r_w + dz_w * dz_w
    cos_p3 = (d_sq - L2 * L2 - L3 * L3) / (2.0 * L2 * L3)

    if cos_p3 < -1.0 or cos_p3 > 1.0:
        return None

    cos_p3 = max(-1.0, min(1.0, cos_p3))
    p3 = -math.acos(cos_p3) if elbow_up else math.acos(cos_p3)

    k1 = L2 + L3 * math.cos(p3)
    k2 = L3 * math.sin(p3)
    p2 = math.atan2(dz_w, r_w) - math.atan2(k2, k1)
    p4 = phi_ee - (p2 + p3)

    # Convert elevation pitch angles (p2, p3, p4) to URDF +Y right-hand joint angles (theta = -p)
    theta2 = -p2
    theta3 = -p3
    theta4 = -p4

    # Verify joint limits
    for idx, val in enumerate([0.0, theta2, theta3, theta4]):
        low, high = JOINT_LIMITS[idx]
        if val < low or val > high:
            return None

    # Verify intermediate elbow and wrist heights remain safely above the working plane
    z_elbow = Z_SHOULDER + L2 * math.sin(p2)
    z_wrist = Z_SHOULDER + dz_w
    if z_elbow < 0.015 or z_wrist < 0.015:
        return None

    return (theta2, theta3, theta4)


def inverse_kinematics(x: float, y: float, z: float) -> Optional[List[float]]:
    # Analytical Inverse Kinematics for the 4-DOF arm: (x, y, z) -> [theta1, theta2, theta3, theta4]
    if z < 0.0:
        return None

    # 1. Base yaw angle around Z-axis
    r = math.hypot(x, y)
    theta1 = math.atan2(y, x) if r > 1e-6 else 0.0

    # 2. Check spherical workspace bound from shoulder joint
    dz = z - Z_SHOULDER
    dist_from_shoulder = math.hypot(r, dz)
    if dist_from_shoulder > MAX_REACH + 1e-6:
        return None

    # 3. Search over candidate end-effector approach pitch angles
    preferred_pitches = [0.0, -0.25, -0.5, -0.75, -1.0, 0.25, 0.5, -1.25, 0.75, 1.0, -1.5, 1.25]
    fine_grid = [math.radians(deg) for deg in range(-90, 91, 5)]
    candidate_pitches = preferred_pitches + fine_grid

    for elbow_up in (True, False):
        for phi_ee in candidate_pitches:
            sol = _solve_2link_for_pitch(r, dz, phi_ee, elbow_up=elbow_up)
            if sol is not None:
                theta2, theta3, theta4 = sol
                return [theta1, theta2, theta3, theta4]

    return None


if __name__ == "__main__":
    home_xyz = forward_kinematics([0.0, 0.0, 0.0, 0.0])
    print(f"Home FK (0,0,0,0) -> x={home_xyz[0]:.4f}, y={home_xyz[1]:.4f}, z={home_xyz[2]:.4f}")

    for label, target in [
        ("Pick (0.1, 0.0, 0.2)", (0.1, 0.0, 0.2)),
        ("Drop (0.2, 0.1, 0.05)", (0.2, 0.1, 0.05)),
    ]:
        q = inverse_kinematics(*target)
        if q is None:
            print(f"{label} -> UNREACHABLE")
        else:
            fk_check = forward_kinematics(q)
            err_mm = math.dist(target, fk_check) * 1000.0
            print(f"{label} -> joints={[round(v, 3) for v in q]}, FK_err={err_mm:.3f} mm")
