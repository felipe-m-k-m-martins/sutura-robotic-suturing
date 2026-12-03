"""Forward kinematics of the Niryo Ned (Ned 1), from the official Niryo URDF.

Simulation and analysis tool only: it computes poses from joint angles and
does not talk to the robot.

Source of the parameters: the URDF of the Ned in the niryo_robot_description
package of the official Niryo ROS stack (NiryoRobotics/ned_ros):

    https://github.com/NiryoRobotics/ned_ros/blob/a9f54963b81f4ac094335b3f96b0e4fa727b8b74/niryo_robot_description/urdf/ned/without_mesh_niryo_ned.urdf.xacro
    https://github.com/NiryoRobotics/ned_ros/blob/a9f54963b81f4ac094335b3f96b0e4fa727b8b74/niryo_robot_description/urdf/ned/niryo_ned_param.urdf.xacro

Each joint is the fixed transform of its <origin> (xyz in metres, then
roll, pitch and yaw about fixed x, y and z axes, as in URDF) followed by a
rotation of the joint angle about its local z axis. The last fixed
transform goes from hand_link to tool_link, the frame whose pose PyNiryo
returns with get_pose and forward_kinematics. Poses are given as
(x, y, z) in metres and (roll, pitch, yaw) in radians, in the base_link
frame.

The NED2 set below is the Ned2 URDF of the same repository. It is only
used by the tests, to check this chain code against forward kinematics
values published by Niryo for the Ned2 in the PyNiryo test suite.

Usage:
    python hardware/kinematics/ned_fk.py 0 0.3 -1.3 0 0 0
    python hardware/kinematics/ned_fk.py            # PyNiryo home pose
    python hardware/kinematics/ned_fk.py --figure images/ned-fk-home.png
"""
import argparse
import sys
from math import pi

import numpy as np

# (joint name, origin xyz [m], origin rpy [rad]) from the Ned URDF.
NED = {
    "joints": [
        ("joint_1", (0.0, 0.0, 0.1065), (0.0, 0.0, 0.0)),
        ("joint_2", (0.0, 0.0, 0.065), (pi / 2, -pi / 2, 0.0)),
        ("joint_3", (0.221, -0.012, 0.0), (0.0, 0.0, -pi / 2)),
        ("joint_4", (0.047, 0.0325, 0.0), (0.0, pi / 2, 0.0)),
        ("joint_5", (0.0, 0.0, 0.188), (pi, -pi / 2, pi)),
        ("joint_6", (0.0197, 0.00925, 0.0), (0.0, pi / 2, 0.0)),
    ],
    # hand_tool_joint, with distance_hand_tool = 0.0215 m from the param file
    "tool": ((0.0, 0.0, 0.0215), (-pi / 2, -pi / 2, 0.0)),
    # Joint limits [deg] from niryo_ned_param.urdf.xacro
    "limits_deg": [(-170.0, 170.0), (-109.44, 34.96), (-76.78, 89.96),
                   (-119.75, 119.75), (-110.01, 60.17), (-144.96, 144.96)],
}

# Ned2 URDF of the same repository (urdf/ned2), used only to check the chain code.
NED2 = {
    "joints": [
        ("joint_1", (0.0, 0.0, 0.1013), (0.0, 0.0, 0.0)),
        ("joint_2", (0.0, 0.0, 0.065), (pi / 2, 0.0, 0.0)),
        ("joint_3", (0.012, 0.221, 0.0), (0.0, 0.0, pi / 2)),
        ("joint_4", (0.0325, -0.065, 0.0), (pi / 2, 0.0, 0.0)),
        ("joint_5", (0.0, 0.0, 0.17), (-pi / 2, 0.0, 0.0)),
        ("joint_6", (0.00925, -0.0197, 0.0), (pi / 2, 0.0, 0.0)),
    ],
    "tool": ((0.0, 0.0, 0.0285), (pi, -pi / 2, 0.0)),
    "limits_deg": None,
}

# Home pose of PyNiryo 1.0.5, move_to_home_pose: "a position where the forearm
# lays on shoulder".
# https://github.com/NiryoRobotics/pyniryo/blob/v1.0.5/pyniryo/api/tcp_client.py
PYNIRYO_HOME = (0.0, 0.3, -1.3, 0.0, 0.0, 0.0)

# Home used by calib_ned.py (cfg.home and SimNiryo.HOME) and teste_juntas.py (HOME).
SCRIPTS_HOME = (0.0, 0.5, -1.25, 0.0, 0.0, 0.0)


def rot_rpy(roll, pitch, yaw):
    """Rotation matrix of URDF rpy angles: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


def transform(xyz, rpy):
    t = np.eye(4)
    t[:3, :3] = rot_rpy(*rpy)
    t[:3, 3] = xyz
    return t


def rot_z(q):
    t = np.eye(4)
    c, s = np.cos(q), np.sin(q)
    t[:2, :2] = [[c, -s], [s, c]]
    return t


def frames(q, robot=NED):
    """4x4 transforms of every joint frame and of tool_link, in base_link."""
    if len(q) != 6:
        raise ValueError("six joint angles are needed")
    t = np.eye(4)
    out = [t.copy()]
    for (_, xyz, rpy), qi in zip(robot["joints"], q):
        t = t @ transform(xyz, rpy) @ rot_z(qi)
        out.append(t.copy())
    out.append(t @ transform(*robot["tool"]))
    return out


def rpy_from_matrix(r):
    """Roll, pitch, yaw of a rotation matrix (same convention as rot_rpy)."""
    pitch = np.arcsin(np.clip(-r[2, 0], -1.0, 1.0))
    roll = np.arctan2(r[2, 1], r[2, 2])
    yaw = np.arctan2(r[1, 0], r[0, 0])
    return roll, pitch, yaw


def forward_kinematics(q, robot=NED):
    """Pose of tool_link: (x, y, z) [m], (roll, pitch, yaw) [rad]."""
    t = frames(q, robot)[-1]
    return t[:3, 3].copy(), np.array(rpy_from_matrix(t[:3, :3]))


def within_limits(q, robot=NED):
    lim = robot["limits_deg"]
    return all(lo <= np.degrees(qi) <= hi for qi, (lo, hi) in zip(q, lim))


def clean(v, digits):
    """Round for printing without a negative zero."""
    return round(float(v), digits) + 0.0


def make_figure(path):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7.2, 5.4), dpi=150)
    cases = [((0.0,) * 6, "all joints at 0", "#9a9a9a"),
             (PYNIRYO_HOME, "PyNiryo home (0, 0.3, -1.3, 0, 0, 0)", "#1f4e79"),
             (SCRIPTS_HOME, "home of the scripts (0, 0.5, -1.25, 0, 0, 0)", "#c0392b")]
    for q, label, color in cases:
        pts = np.array([f[:3, 3] for f in frames(q)]) * 1000
        ax.plot(pts[:, 0], pts[:, 2], "-o", color=color, ms=3.5, lw=1.6, label=label)
        p, rpy = forward_kinematics(q)
        ax.annotate(f"({p[0] * 1000:.1f}, {p[2] * 1000:.1f}) mm\npitch {clean(rpy[1], 2):.2f} rad",
                    (p[0] * 1000, p[2] * 1000), textcoords="offset points", xytext=(-40, 10) if q == (0.0,) * 6 else (8, -4),
                    fontsize=7.5, color=color)
    ax.axhline(0, color="#222222", lw=0.8)
    ax.set_aspect("equal")
    ax.set_xlim(-130, 420)
    ax.set_ylim(-20, 500)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("z [mm]")
    ax.set_title("Niryo Ned, forward kinematics from the official URDF (y = 0 plane)\n"
                 "points: joint frames and tool_link", fontsize=9)
    ax.grid(color="#e5e5e5", lw=0.6)
    ax.legend(fontsize=7.5, loc="lower right")
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Forward kinematics of the Niryo Ned (Ned 1).")
    parser.add_argument("q", nargs="*", type=float, help="six joint angles [rad] (default: PyNiryo home)")
    parser.add_argument("--figure", help="write a figure of three poses to this PNG file")
    args = parser.parse_args(argv)
    q = args.q or list(PYNIRYO_HOME)
    if len(q) != 6:
        parser.error("give six joint angles")
    p, rpy = forward_kinematics(q)
    print("joints [rad]: " + ", ".join(f"{v:.4f}" for v in q))
    x, y, z = (clean(v * 1000, 1) for v in p)
    roll, pitch, yaw = (clean(v, 3) for v in rpy)
    print(f"tool_link position [mm]: x = {x:.1f}, y = {y:.1f}, z = {z:.1f}")
    print(f"tool_link orientation [rad]: roll = {roll:.3f}, pitch = {pitch:.3f}, yaw = {yaw:.3f}")
    print("within the URDF joint limits: " + ("yes" if within_limits(q) else "no"))
    if args.figure:
        make_figure(args.figure)
        print(f"figure written to {args.figure}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
