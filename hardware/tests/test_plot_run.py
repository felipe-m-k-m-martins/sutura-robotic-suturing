"""Tests of hardware/tools/plot_run.py on runs made in --sim mode (fake robot)."""
import re
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("matplotlib")

HARDWARE = Path(__file__).resolve().parents[1]
SCRIPTS = HARDWARE / "scripts"
sys.path.insert(0, str(HARDWARE / "tools"))

import plot_run  # noqa: E402


def sim_run(script, args, tmp):
    proc = subprocess.run([sys.executable, str(SCRIPTS / script), "--sim", *args, "--out", str(tmp / "out")],
                          cwd=tmp, capture_output=True, text=True, timeout=300, stdin=subprocess.DEVNULL)
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]
    runs = sorted((tmp / "out").glob("*_sim"))
    assert len(runs) == 1
    return proc, runs[0]


def test_drawing_plot_matches_script_summary(tmp_path):
    proc, run = sim_run("desenho_caneta.py", [], tmp_path)
    png = tmp_path / "drawing.png"
    assert plot_run.main([str(run), "--out", str(png)]) == 0
    assert png.stat().st_size > 10000

    stats = plot_run.plot_drawing(run, tmp_path / "again.png")
    # The script prints the mean and max XY error of each figure with registered vertices.
    printed = [(float(a), float(b)) for a, b in
               re.findall(r"vertices registrados \d+ \| erro xy medio ([\d.]+) mm, max ([\d.]+) mm", proc.stdout)]
    assert len(printed) == len(stats)
    for (mean, mx), (_, _, m, x) in zip(printed, stats):
        assert m == pytest.approx(mean, abs=0.006)
        assert x == pytest.approx(mx, abs=0.006)


def test_calibration_plot(tmp_path):
    _, run = sim_run("calib_ned.py", ["--yes", "--only", "C0,C1,C2,C3,C4"], tmp_path)
    assert plot_run.main([str(run)]) == 0
    assert (run / "plot_run.png").stat().st_size > 10000
    summary = plot_run.plot_calibration(run, tmp_path / "calib.png")
    assert set(summary) == {"C2_max_abs_mrad", "C4_mean_mm"}
    assert 0 < summary["C4_mean_mm"] < 5


def test_unknown_folder_is_skipped(tmp_path, capsys):
    assert plot_run.main([str(tmp_path)]) == 0
    assert "skipped" in capsys.readouterr().err
