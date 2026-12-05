"""Checks of hardware/cad/pen_holder_dimensions.py against the STEP model (needs OCP)."""
import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("OCP")

CAD = Path(__file__).resolve().parents[1] / "cad"
sys.path.insert(0, str(CAD))

import pen_holder_dimensions as phd  # noqa: E402


@pytest.fixture(scope="module")
def m():
    return phd.measure()


def test_overall(m):
    assert m["solids"] == 1
    assert m["size"] == pytest.approx([22.50, 115.00, 21.33], abs=0.01)
    assert m["width"] == pytest.approx(m["size"][0], abs=1e-3)
    assert m["mating_face_z"] - m["block_bottom_z"] == pytest.approx(m["size"][2], abs=1e-3)
    assert m["volume_cm3"] == pytest.approx(17.22, abs=0.01)
    assert m["area_cm2"] == pytest.approx(95.3, abs=0.1)
    # The default OCP box is the one used by workspace.step_measurements.
    assert m["loose_size"] == pytest.approx([43.27, 115.00, 24.00], abs=0.01)


def test_channel(m):
    assert m["channel_radius"] == pytest.approx(9.35, abs=1e-3)
    assert m["channel_y"] == pytest.approx((22.0, 115.0), abs=1e-3)
    assert m["mating_face_z"] == pytest.approx(-1.0, abs=1e-3)
    assert m["outer_radius"] == pytest.approx(13.0, abs=1e-3)
    assert m["wall_bottom"] == pytest.approx(3.65, abs=1e-3)
    assert m["lip_width"] == pytest.approx(11.25 - np.sqrt(9.35**2 - 1.0), abs=1e-3)


def test_block_and_holes(m):
    assert m["block_length"] == pytest.approx(22.0, abs=1e-3)
    assert m["block_bottom_z"] == pytest.approx(-22.33, abs=0.01)
    assert m["step_z"] == pytest.approx(-9.83, abs=0.01)
    assert m["fillet_radius"] == pytest.approx(4.0, abs=1e-3)
    assert m["upper_front_y"] == pytest.approx(10.0, abs=1e-3)
    assert m["cone_y"] == pytest.approx((15.0, 22.0), abs=0.01)
    assert m["cone_semi_angle_deg"] == pytest.approx(59.74, abs=0.01)
    assert m["hole_x"] == pytest.approx([-7.25, 7.25], abs=1e-3)
    assert m["hole_z"] == pytest.approx((m["block_bottom_z"] + m["step_z"]) / 2, abs=0.01)
    assert m["hole_small_diameter"] == pytest.approx(2.9, abs=1e-3)
    assert m["hole_small_y"] == pytest.approx((0.0, 3.0), abs=1e-3)
    assert m["hole_large_diameter"] == pytest.approx(5.5, abs=1e-3)
    assert m["hole_large_y"] == pytest.approx((3.0, 20.9), abs=0.01)


def test_mesh_volume(m):
    # Volume of the closed tessellation by the divergence theorem.
    tris = phd.triangles(phd.load_shape())
    vol = np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum() / 6.0
    assert vol / 1000.0 == pytest.approx(m["volume_cm3"], rel=0.01)


def test_figure(tmp_path, m):
    pytest.importorskip("matplotlib")
    out = tmp_path / "views.png"
    phd.make_figure(out, m)
    assert out.exists() and out.stat().st_size > 10000
