"""Tests of hardware/kinematics/ned_fk.py (forward kinematics from the official Niryo URDF)."""
import sys
from math import cos, sin
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kinematics"))

import ned_fk  # noqa: E402

# Lengths of the Ned URDF in the vertical plane of the arm, (x, z) with all joints at 0 [m]
SHOULDER_Z = 0.1065 + 0.065            # base to joint 2
ARM = (0.012, 0.221)                   # joint 2 to joint 3
FOREARM = (0.047 + 0.188, 0.0325)      # joint 3 to joint 5
HAND = (0.0197 + 0.0215, 0.00925)      # joint 5 to tool_link


def rot(v, a):
    return (v[0] * cos(a) - v[1] * sin(a), v[0] * sin(a) + v[1] * cos(a))


def planar(q2, q3, q5=0.0):
    """Closed form for joint 1 = joint 4 = joint 6 = 0: the arm stays in the x-z plane."""
    a = rot(ARM, q2)
    f = rot(FOREARM, q2 + q3)
    h = rot(HAND, q2 + q3 + q5)
    return a[0] + f[0] + h[0], SHOULDER_Z + a[1] + f[1] + h[1], -(q2 + q3 + q5)


def test_all_joints_at_zero():
    p, rpy = ned_fk.forward_kinematics([0.0] * 6)
    assert p == pytest.approx([0.2882, 0.0, 0.43425], abs=1e-9)
    assert rpy == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)


@pytest.mark.parametrize("q", [ned_fk.PYNIRYO_HOME, ned_fk.SCRIPTS_HOME])
def test_home_pose_matches_closed_form(q):
    p, rpy = ned_fk.forward_kinematics(q)
    x, z, pitch = planar(q[1], q[2])
    assert p == pytest.approx([x, 0.0, z], abs=1e-9)
    assert rpy[1] == pytest.approx(pitch, abs=1e-9)
    assert rpy[0] == pytest.approx(0.0, abs=1e-9)
    assert rpy[2] == pytest.approx(0.0, abs=1e-9)
    assert ned_fk.within_limits(q)


def test_pyniryo_home_values():
    # Forearm laid on the shoulder: tool_link low and close to the base, pointing down at 1 rad.
    p, rpy = ned_fk.forward_kinematics(ned_fk.PYNIRYO_HOME)
    assert p * 1000 == pytest.approx([130.5, 0.0, 176.3], abs=0.05)
    assert rpy[1] == pytest.approx(1.0, abs=1e-9)


def test_wrist_joint_closed_form():
    for q5 in (-0.8, 0.4, 1.0):
        q = (0.0, 0.2, -0.6, 0.0, q5, 0.0)
        p, rpy = ned_fk.forward_kinematics(q)
        x, z, pitch = planar(q[1], q[2], q5)
        assert p == pytest.approx([x, 0.0, z], abs=1e-9)
        assert rpy[1] == pytest.approx(pitch, abs=1e-9)


def test_joint_1_turns_the_arm_about_z():
    q = np.array(ned_fk.PYNIRYO_HOME)
    p0, _ = ned_fk.forward_kinematics(q)
    for q1 in (-1.2, 0.5, 2.0):
        q[0] = q1
        p, rpy = ned_fk.forward_kinematics(q)
        assert p == pytest.approx([p0[0] * cos(q1), p0[0] * sin(q1), p0[2]], abs=1e-9)
        assert rpy[2] == pytest.approx(q1, abs=1e-9)


def test_joint_6_only_rolls_the_tool():
    base = (0.3, 0.1, -0.9, 0.4, -0.5, 0.0)
    p0 = ned_fk.frames(base)[-1]
    p1 = ned_fk.frames(base[:5] + (1.1,))[-1]
    assert p1[:3, 3] == pytest.approx(p0[:3, 3], abs=1e-12)
    # tool_link x axis is the axis of joint 6 (approach direction of the tool)
    assert p1[:3, 0] == pytest.approx(p0[:3, 0], abs=1e-12)


def test_chain_against_values_published_by_niryo():
    # PyNiryo test suite, Test03Kinematics: joints and poses of the Ned2, poses rounded to 0.01.
    # https://github.com/NiryoRobotics/pyniryo/blob/a6f02c0bc440bdb156e1320778e70647854d3869/tests/02_move_functions.py
    cases = [((0.32, -0.01, -1.29, -2.09, 0.92, 0.01), (0.08, 0.070, 0.14, -0.31, 0.76, 2.19)),
             ((1.43, -0.12, 1.05, 1.26, 0.92, 0.01), (0.06, 0.15, 0.62, 2.33, -0.68, 0.08))]
    for q, ref in cases:
        p, rpy = ned_fk.forward_kinematics(q, ned_fk.NED2)
        assert p == pytest.approx(ref[:3], abs=0.006)
        assert rpy == pytest.approx(ref[3:], abs=0.011)


def test_rotation_matrices_are_orthonormal():
    for t in ned_fk.frames((0.7, -0.4, 0.5, 1.0, -0.6, 2.0)):
        r = t[:3, :3]
        assert r @ r.T == pytest.approx(np.eye(3), abs=1e-12)
        assert np.linalg.det(r) == pytest.approx(1.0, abs=1e-12)


def test_command_line(capsys):
    assert ned_fk.main(["0", "0.3", "-1.3", "0", "0", "0"]) == 0
    out = capsys.readouterr().out
    assert "x = 130.5" in out and "z = 176.3" in out
    assert "within the URDF joint limits: yes" in out
