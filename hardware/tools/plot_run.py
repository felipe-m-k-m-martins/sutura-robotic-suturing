"""Plots of a run of calib_ned.py or desenho_caneta.py.

Reads the files that the two scripts write in their output folder (one folder
per run, for example out/20261202_101500_sim/) and draws:

- for desenho_caneta.py (medicoes.csv): the commanded figures in the XY plane
  with the pose read at each registered vertex, and the XY error of every
  vertex grouped by figure;
- for calib_ned.py (C2.csv, C3.csv, C4.csv): the joint error of the offset and
  backlash test per joint, the TCP deviation against time after each move of
  the settling test, and the mean 3D error on each cell of the workspace grid.

The tool only reads files. It works on runs made with --sim (fake robot) and
on runs from the arm, since both write the same columns.

Usage:
    python hardware/tools/plot_run.py RUN_DIR [RUN_DIR ...] [--out FILE.png]

With several folders, one figure is written per folder. Without --out the
figure goes to RUN_DIR/plot_run.png.
"""
import argparse
import csv
import json
import sys
from collections import OrderedDict, defaultdict
from pathlib import Path

import numpy as np

BLUE = "#2f6db3"
ORANGE = "#d9822b"
GRAY = "#8a8a8a"


def read_rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def field(text):
    """Decode a JSON column; empty cells give None."""
    if text is None or text == "":
        return None
    return json.loads(text)


def style(ax):
    ax.grid(color="#dddddd", lw=0.6)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def run_kind(run_dir):
    if (run_dir / "medicoes.csv").exists():
        return "drawing"
    if any((run_dir / ("%s.csv" % m)).exists() for m in ("C2", "C3", "C4")):
        return "calibration"
    return None


def title_suffix(run_dir):
    return " (fake robot, --sim)" if run_dir.name.endswith("_sim") else ""


# desenho_caneta.py

def drawing_data(run_dir):
    """Registered vertices per figure: dict tag -> (targets Nx3, read Nx3) in mm."""
    figs = OrderedDict()
    for r in read_rows(run_dir / "medicoes.csv"):
        if r["fase"] != "vertice":
            continue
        tag = field(r["extra"])["fig"]
        alvo, lido = field(r["alvo"]), field(r["lido"])
        figs.setdefault(tag, ([], []))
        figs[tag][0].append(alvo[:3])
        figs[tag][1].append(lido[:3])
    return OrderedDict((k, (np.array(a), np.array(b))) for k, (a, b) in figs.items())


def plot_drawing(run_dir, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figs = drawing_data(run_dir)
    if not figs:
        raise SystemExit("%s: medicoes.csv has no registered vertices" % run_dir)

    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(12, 5), dpi=130,
                                   gridspec_kw=dict(width_ratios=[1, 1.15]))
    for k, (tgt, got) in enumerate(figs.values()):
        ax0.plot(tgt[:, 0], tgt[:, 1], color=GRAY, lw=1.2, label="commanded vertices" if k == 0 else None)
        ax0.plot(got[:, 0], got[:, 1], "o", ms=4, color=BLUE, label="pose read at the vertex" if k == 0 else None)
    ax0.set_aspect("equal")
    ax0.set_xlabel("x [mm]")
    ax0.set_ylabel("y [mm]")
    ax0.set_title("Figures drawn, XY plane" + title_suffix(run_dir), fontsize=10)
    ax0.legend(fontsize=8, frameon=False, loc="best")
    style(ax0)

    tags = list(figs)
    stats = []
    for i, tag in enumerate(tags):
        tgt, got = figs[tag]
        exy = np.linalg.norm(got[:, :2] - tgt[:, :2], axis=1)
        jitter = (np.arange(len(exy)) - (len(exy) - 1) / 2) * min(0.5 / max(len(exy), 1), 0.04)
        ax1.plot(i + jitter, exy, "o", ms=4, color=BLUE, alpha=0.8)
        ax1.plot([i - 0.3, i + 0.3], [exy.mean()] * 2, color="#222222", lw=1.5)
        stats.append((tag, len(exy), exy.mean(), exy.max()))
    ax1.set_xticks(range(len(tags)))
    ax1.set_xticklabels(tags, rotation=0, fontsize=8)
    ax1.set_xlabel("Figure")
    ax1.set_ylabel("XY error at the vertex [mm]")
    ax1.set_ylim(bottom=0)
    ax1.set_title("XY error per vertex (bar: mean of the figure)", fontsize=10)
    style(ax1)

    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)

    print("figure   vertices   mean xy [mm]   max xy [mm]")
    for tag, n, m, mx in stats:
        print("%-8s %8d %14.3f %13.3f" % (tag, n, m, mx))
    return stats


# calib_ned.py

def plot_calibration(run_dir, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.6), dpi=120,
                             gridspec_kw=dict(width_ratios=[1, 1, 0.9]))
    summary = {}

    # C2: joint error per joint, offset, gain and backlash test
    ax = axes[0]
    path = run_dir / "C2.csv"
    if path.exists():
        per_joint = defaultdict(list)
        for r in read_rows(path):
            ex = field(r["extra"])
            per_joint[ex["j"]].append(float(field(r["erro"])) * 1e3)
        joints = sorted(per_joint)
        for j in joints:
            e = np.array(per_joint[j])
            x = j + (np.arange(len(e)) - (len(e) - 1) / 2) * (0.5 / len(e))
            ax.plot(x, e, "o", ms=3, color=BLUE, alpha=0.6)
            ax.plot([j - 0.3, j + 0.3], [e.mean()] * 2, color="#222222", lw=1.5)
        ax.axhline(0, color=GRAY, lw=0.8)
        ax.set_xticks(joints)
        ax.set_xticklabels(["J%d" % j for j in joints])
        summary["C2_max_abs_mrad"] = max(np.abs(per_joint[j]).max() for j in joints)
    else:
        ax.text(0.5, 0.5, "no C2.csv", ha="center", transform=ax.transAxes)
    ax.set_ylabel("Joint error, read minus target [mrad]")
    ax.set_title("C2: joint error (bar: mean)", fontsize=10)
    style(ax)

    # C3: TCP deviation against time after each move
    ax = axes[1]
    path = run_dir / "C3.csv"
    if path.exists():
        curves = defaultdict(list)
        for r in read_rows(path):
            ex = field(r["extra"])
            curves[(ex["mov"], ex["rep"])].append((ex["t"], field(r["erro"])[1]))
        done = set()
        for (mov, rep), pts in curves.items():
            pts = np.array(sorted(pts))
            cart = mov.startswith("cart")
            kind = "Cartesian moves" if cart else "joint moves"
            ax.plot(pts[:, 0], pts[:, 1], color=ORANGE if cart else BLUE, lw=1.0, alpha=0.6,
                    label=kind if kind not in done else None)
            done.add(kind)
        ax.set_ylim(bottom=0)
        ax.legend(fontsize=8, frameon=False)
    else:
        ax.text(0.5, 0.5, "no C3.csv", ha="center", transform=ax.transAxes)
    ax.set_xlabel("Time after the move command returns [s]")
    ax.set_ylabel("TCP distance to the final pose [mm]")
    ax.set_title("C3: settling after each move", fontsize=10)
    style(ax)

    # C4: mean 3D error on each cell of the grid (phase A, all approach modes)
    ax = axes[2]
    path = run_dir / "C4.csv"
    if path.exists():
        cells = defaultdict(list)
        xy = {}
        for r in read_rows(path):
            ex = field(r["extra"])
            if ex.get("phase") != "A":
                continue
            key = (ex["ix"], ex["iy"])
            e = field(r["erro"])
            cells[key].append(float(np.linalg.norm(e[:3])))
            xy[key] = field(r["alvo"])[:2]
        keys = sorted(cells)
        x = np.array([xy[k][0] for k in keys]) * 1e3
        y = np.array([xy[k][1] for k in keys]) * 1e3
        m = np.array([np.mean(cells[k]) for k in keys])
        sc = ax.scatter(x, y, c=m, s=380, cmap="Blues", vmin=0, edgecolors="#444444", linewidths=0.5)
        for xi, yi, mi in zip(x, y, m):
            ax.text(xi, yi, "%.2f" % mi, ha="center", va="center", fontsize=7,
                    color="white" if mi > 0.6 * m.max() else "#222222")
        fig.colorbar(sc, ax=ax, fraction=0.046, pad=0.04, label="mean 3D error [mm]")
        ax.set_aspect("equal")
        pad = 25
        ax.set_xlim(x.min() - pad, x.max() + pad)
        ax.set_ylim(y.min() - pad, y.max() + pad)
        summary["C4_mean_mm"] = float(np.mean([e for k in keys for e in cells[k]]))
    else:
        ax.text(0.5, 0.5, "no C4.csv", ha="center", transform=ax.transAxes)
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_title("C4: repeatability over the grid", fontsize=10)
    style(ax)

    fig.suptitle("calib_ned.py run %s%s" % (run_dir.name, title_suffix(run_dir)), fontsize=11)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)

    for k, v in summary.items():
        print("%s: %.3f" % (k, v))
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description="Plots of a calib_ned.py or desenho_caneta.py run")
    parser.add_argument("runs", nargs="+", type=Path, help="output folder of one run")
    parser.add_argument("--out", type=Path, help="PNG file (only with a single run folder)")
    args = parser.parse_args(argv)
    if args.out and len(args.runs) > 1:
        parser.error("--out needs a single run folder")

    for run_dir in args.runs:
        kind = run_kind(run_dir)
        if kind is None:
            print("%s: no medicoes.csv or C2/C3/C4.csv, skipped" % run_dir, file=sys.stderr)
            continue
        out = args.out or (run_dir / "plot_run.png")
        print("%s (%s) -> %s" % (run_dir, kind, out))
        if kind == "drawing":
            plot_drawing(run_dir, out)
        else:
            plot_calibration(run_dir, out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
