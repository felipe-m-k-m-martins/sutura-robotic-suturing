"""Tests of hardware/tools/suture_path.py (running suture path, computation only)."""
import csv
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))

import suture_path as sp  # noqa: E402


def test_stitch_points_follow_the_linear_pattern():
    pts = sp.stitch_points((240.0, 0.0), 60.0)
    assert len(pts) == 11                       # int((60 - 2 * 3) // 5) + 1
    ys = [e[1] for e, _ in pts]
    assert ys[0] == pytest.approx(-27.0)
    assert np.diff(ys) == pytest.approx(np.full(10, 5.0))
    for e, x in pts:
        assert e[0] == pytest.approx(244.0) and x[0] == pytest.approx(236.0)
        assert e[1] == x[1]
    assert sp.stitch_points((240.0, 0.0), 5.0) == []


@pytest.mark.parametrize("depth", [2.0, 4.0, 6.0])
def test_needle_arc(depth):
    entry, exit_ = (244.0, 3.0), (236.0, 3.0)
    pts = np.array(sp.needle_arc(entry, exit_, 50.0, depth, step=0.2))
    radius, _ = sp.arc_geometry(4.0, depth)
    centre = np.array([240.0, 3.0, 50.0 - depth + radius])
    assert pts[0] == pytest.approx([244.0, 3.0, 50.0])
    assert np.linalg.norm(pts - centre, axis=1) == pytest.approx(np.full(len(pts), radius))
    assert pts[:, 2].min() == pytest.approx(50.0 - depth, abs=0.01)
    assert np.all(pts[1:, 2] < 50.0)            # every point after the entry is under the surface
    assert pts[:, 1] == pytest.approx(np.full(len(pts), 3.0))
    if depth <= 4.0:                            # up to a half circle the tip only moves towards the exit
        assert np.all(np.diff(pts[:, 0]) < 0)
    else:                                       # deeper arcs go past the entry and the exit under the surface
        assert pts[:, 0].max() > 244.0 and pts[-1, 0] < 240.0
    assert np.linalg.norm(np.diff(pts, axis=0), axis=1).max() <= 0.2 + 1e-9


def test_path_order_and_segments():
    path, pts = sp.build_path()
    xyz = np.array([p for p, _, _ in path])
    seg = [s for _, s, _ in path]
    assert np.linalg.norm(np.diff(xyz, axis=0), axis=1).max() <= sp.STEP_MM + 1e-9
    assert seg[0] == "approach" and seg[-1] == "retreat"
    assert seg.count("over the top") > 0
    # only the needle passes go under the surface
    below = xyz[:, 2] < sp.SURFACE_Z_MM - 1e-9
    assert all(s == "pass" for s, b in zip(seg, below) if b)
    assert xyz[:, 2].min() == pytest.approx(sp.SURFACE_Z_MM - sp.DEPTH_MM, abs=0.05)
    # each pass starts at its entry; the travel over the top ends above the next entry
    for i, (entry, _) in enumerate(pts, start=1):
        first = next(p for p, s, st in path if st == i and s == "pass")
        assert first == pytest.approx([entry[0], entry[1], sp.SURFACE_Z_MM])


def test_pen_version_stays_at_the_press_depth():
    path, _ = sp.build_path(pen=True)
    z = np.array([p[2] for p, _, _ in path])
    assert z.min() == pytest.approx(sp.SURFACE_Z_MM - sp.PRESS_MM)
    passes = [p for p, s, _ in path if s == "pass"]
    assert all(p[2] == pytest.approx(sp.SURFACE_Z_MM - sp.PRESS_MM) for p in passes)


def test_joints_rebuild_the_path():
    path, _ = sp.build_path()
    joints, ok = sp.solve_joints(path)
    assert ok.all()
    for k in range(0, len(path), 23):
        assert sp.tip_from_joints(joints[k]) == pytest.approx(path[k][0], abs=1e-6)
    lim = sp.ws.joint_limits()
    for j in (0, 1, 2, 4):
        assert np.all(joints[:, j] >= lim[j][0]) and np.all(joints[:, j] <= lim[j][1])
    assert np.abs(np.diff(joints, axis=0)).max() < 0.01   # no elbow flip along the path


def test_out_of_reach_is_reported(tmp_path):
    assert sp.main(["--surface-z", "400"]) == 2
    out = tmp_path / "path.csv"
    assert sp.main(["--csv", str(out), "--figure", str(tmp_path / "path.png")]) == 0
    rows = list(csv.DictReader(open(out, newline="", encoding="utf-8")))
    assert len(rows) == len(sp.build_path()[0])
    assert all(r["reachable"] == "1" for r in rows)
    assert (tmp_path / "path.png").exists()
