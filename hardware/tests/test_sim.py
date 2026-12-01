"""Tests of the hardware scripts in their --sim mode (fake robot, no arm needed).

They run calib_ned.py and desenho_caneta.py as a user would, write the
results to a temporary folder and check the exit codes and the output files.
"""
import csv
import glob
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
CALIB_MODULES = ["C0", "C1", "C2", "C3", "C4", "C5"]


def run(script, args, cwd):
    proc = subprocess.run(
        [sys.executable, str(SCRIPTS / script), *args],
        cwd=cwd, capture_output=True, text=True, timeout=300,
        stdin=subprocess.DEVNULL,
    )
    return proc


def run_dir(base):
    dirs = sorted(glob.glob(os.path.join(base, "*_sim")))
    assert len(dirs) == 1, dirs
    return Path(dirs[0])


def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


@pytest.fixture(scope="module")
def calib_run(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("calib")
    proc = run("calib_ned.py", ["--sim", "--yes", "--only", ",".join(CALIB_MODULES),
                                "--out", str(tmp / "out")], tmp)
    return proc, run_dir(tmp / "out")


@pytest.fixture(scope="module")
def draw_run(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("draw")
    proc = run("desenho_caneta.py", ["--sim", "--out", str(tmp / "out")], tmp)
    return proc, run_dir(tmp / "out")


# calib_ned.py

def test_calib_exit_code(calib_run):
    proc, _ = calib_run
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]


def test_calib_all_modules_ok(calib_run):
    _, out = calib_run
    summary = json.loads((out / "run_summary.json").read_text(encoding="utf-8"))
    assert summary["sim"] is True
    assert list(summary["modules"]) == CALIB_MODULES
    for name, mod in summary["modules"].items():
        assert mod.get("ok") is True, (name, mod)
    for name in CALIB_MODULES:
        assert (out / ("summary_%s.json" % name)).exists()
    assert (out / "resumo_run.txt").exists()
    assert (out / "console.log").exists()


@pytest.mark.parametrize("name", ["C2", "C3", "C4"])
def test_calib_csv_files(calib_run, name):
    _, out = calib_run
    rows = read_csv(out / ("%s.csv" % name))
    assert len(rows) > 10
    assert list(rows[0]) == ["timestamp", "modulo", "tag", "alvo", "lido", "erro", "extra"]
    assert all(r["modulo"] == name for r in rows)


def test_calib_grid_errors_are_small(calib_run):
    _, out = calib_run
    rows = read_csv(out / "C4.csv")
    for r in rows:
        err = json.loads(r["erro"])
        assert all(abs(e) < 5 for e in err[:3]), r["tag"]


def test_calib_stops_on_temperature_fault(tmp_path):
    proc = run("calib_ned.py", ["--sim", "--yes", "--only", "C0,C1",
                                "--sim-fault", "temp", "--out", str(tmp_path / "out")], tmp_path)
    assert proc.returncode == 1
    summary = json.loads((run_dir(tmp_path / "out") / "run_summary.json").read_text(encoding="utf-8"))
    assert summary["modules"]["C0"]["ok"] is False
    assert "C1" not in summary["modules"]


def test_calib_stops_on_hardware_error(tmp_path):
    proc = run("calib_ned.py", ["--sim", "--yes", "--only", "C0,C1,C2",
                                "--sim-fault", "error", "--out", str(tmp_path / "out")], tmp_path)
    assert proc.returncode == 1
    summary = json.loads((run_dir(tmp_path / "out") / "run_summary.json").read_text(encoding="utf-8"))
    assert "SafetyError" in summary["modules"]["C2"]["error"]


# desenho_caneta.py

def test_draw_exit_code(draw_run):
    proc, _ = draw_run
    assert proc.returncode == 0, proc.stdout[-2000:] + proc.stderr[-2000:]


def test_draw_figures_ok(draw_run):
    proc, out = draw_run
    figures = [l for l in proc.stdout.splitlines() if l.startswith("Figura:")]
    assert len(figures) >= 6
    assert all(l.startswith("Figura: ok") for l in figures)
    assert (out / "resumo_run.txt").exists()


def test_draw_measurements(draw_run):
    _, out = draw_run
    rows = read_csv(out / "medicoes.csv")
    assert len(rows) > 20
    assert list(rows[0]) == ["timestamp", "fase", "tag", "alvo", "lido", "erro", "extra"]
    touch = [r for r in rows if r["fase"] == "toque"]
    assert len(touch) >= 5


def test_draw_is_repeatable(draw_run, tmp_path):
    _, out = draw_run
    proc = run("desenho_caneta.py", ["--sim", "--out", str(tmp_path / "out")], tmp_path)
    assert proc.returncode == 0
    first = [{k: v for k, v in r.items() if k != "timestamp"} for r in read_csv(out / "medicoes.csv")]
    second = [{k: v for k, v in r.items() if k != "timestamp"}
              for r in read_csv(run_dir(tmp_path / "out") / "medicoes.csv")]
    assert first == second


def test_draw_stops_on_temperature_fault(tmp_path):
    proc = run("desenho_caneta.py", ["--sim", "--sim-fault", "temp",
                                     "--out", str(tmp_path / "out")], tmp_path)
    assert proc.returncode != 0
