"""Tests of hardware/kinematics/workspace.py (reachable area of the pen tip, computation only)."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "kinematics"))

import ned_fk  # noqa: E402
import workspace as ws  # noqa: E402


def test_planar_fk_matches_ned_fk():
    rng = np.random.default_rng(3)
    for _ in range(20):
        q2, q3, q5 = rng.uniform(-1.0, 1.0, 3)
        x, z, pitch = ws.planar_fk(q2, q3, q5)
        p, rpy = ned_fk.forward_kinematics([0.0, q2, q3, 0.0, q5, 0.0])
        assert (x, z) == pytest.approx((p[0], p[2]), abs=1e-12)
        assert p[1] == pytest.approx(0.0, abs=1e-12)
        assert pitch == pytest.approx(rpy[1], abs=1e-12)


def test_limits_are_the_tighter_ones():
    lim = ws.joint_limits()
    assert lim[0] == pytest.approx((-2.80, 2.80))
    assert lim[4] == pytest.approx((-1.82, np.radians(60.17)))
    for (lo, hi), (lo_s, hi_s) in zip(lim, ws.SCRIPT_LIMITS):
        assert lo >= lo_s and hi <= hi_s


@pytest.mark.parametrize("pitch", [ws.PITCH, np.pi / 2])
def test_reachable_points_checked_with_full_fk(pitch):
    """Every reachable grid point, rebuilt with the 6-joint chain of ned_fk, puts the tip where asked."""
    rho, z, reach = ws.reach_map(pitch, step_mm=10.0)
    rng = np.random.default_rng(1)
    idx = np.argwhere(reach)
    for k in rng.choice(len(idx), 40, replace=False):
        iz, ir = idx[k]
        yaw = rng.uniform(-2.5, 2.5)
        joints, tip, r = ws.check_with_fk(rho[ir] / 1000.0, z[iz] / 1000.0, pitch, yaw=yaw)
        assert ned_fk.within_limits(joints)
        target = np.array([rho[ir] * np.cos(yaw), rho[ir] * np.sin(yaw), z[iz]]) / 1000.0
        assert tip == pytest.approx(target, abs=1e-9)
        # Rotation matrices are compared: at pitch pi/2 roll and yaw are not unique.
        assert r == pytest.approx(ned_fk.rot_rpy(0.0, pitch, yaw), abs=1e-9)


def test_unreachable_points():
    _, ok = ws.planar_ik(0.60, 0.0)       # beyond the arm length
    assert not ok.any()
    _, ok = ws.planar_ik(0.05, 0.0)       # inside the base column
    assert not ok.any()


def test_values_quoted_in_the_readme():
    rho, z, reach = ws.reach_map()
    expected = {0.0: (128, 477, 5912), 50.0: (145, 464, 5440), 100.0: (151, 445, 4906)}
    for zh, (lo, hi, area) in expected.items():
        ivals = ws.intervals(rho, reach[int(np.argmin(np.abs(z - zh)))])
        assert len(ivals) == 1
        assert ivals[0] == pytest.approx((lo, hi), abs=1.0)
        assert ws.plane_area_cm2(ivals) == pytest.approx(area, abs=1.0)
        assert ws.drawing_area_reachable(ivals)
    top = max(zh for zh, row in zip(z, reach) if ws.drawing_area_reachable(ws.intervals(rho, row)))
    assert top == pytest.approx(225.0, abs=1.0)


def test_cli_and_figure(tmp_path, capsys):
    pytest.importorskip("matplotlib")
    png = tmp_path / "ws.png"
    assert ws.main(["--figure", str(png)]) == 0
    assert png.stat().st_size > 20000
    assert "220 mm" in capsys.readouterr().out


def test_step_measurements():
    pytest.importorskip("OCP")
    m = ws.step_measurements()
    assert m["length_mm"] == pytest.approx(ws.HOLDER_LENGTH_MM, abs=0.01)
    assert m["size_mm"] == pytest.approx((43.27, 115.0, 24.0), abs=0.01)
    assert m["channel_radius_mm"] == pytest.approx(9.35, abs=0.01)
    xs = [x for x, _ in m["screw_holes_mm"]]
    assert sum(xs) == pytest.approx(0.0, abs=1e-6)   # holes symmetric about the pen axis
