"""Path of a continuous (running) suture over a straight incision, as a concept.

Simulation only. The script computes a path and checks it against the
kinematics of hardware/kinematics/. It does not talk to the robot, and the
path was not run on the arm.

Stitch points: the ones of the LinearPatternGenerator of the team package
(src/sutura/sutura/planning/patterns/linear_pattern.py) and of the zigzag of
desenho_caneta.py: incision along y, first stitch 3 mm from the start, one
stitch every 5 mm, entry 4 mm on the +x side and exit 4 mm on the -x side.

Running suture: the needle goes in at the entry of stitch i, passes under the
surface and comes out at the exit on the other side; the thread then crosses
over the top of the incision, diagonally, to the entry of stitch i + 1. Each
stitch of the path is:

1. descent from the clearance height to the entry point;
2. needle pass from the entry to the exit, on the circular arc of the
   vertical plane through both points whose lowest point is `depth` below the
   surface, under the incision (the path of the tip of a curved needle of
   that radius);
3. lift from the exit to the clearance height;
4. travel over the top to the point above the next entry.

The path starts and ends at the travel height above the first entry and the
last exit. Knots, the thread tension and the tissue are not modelled. With
--pen the pass is a straight line at the surface minus the pen press of
desenho_caneta.py (0.5 mm), so the same path can be drawn on paper.

Orientation and reachability: the pen orientation of desenho_caneta.py (roll
0, pitch 1.50 rad, yaw = atan2(y, x)) and the tool length of workspace.py
(gripper 85 mm, holder 115 mm, 20 mm of pen out of the holder). The tool
orientation is the same for every point, so this is the path of the tip
only: a real curved needle would also have to turn about the incision axis
during the pass. For every point the script solves joints 2, 3 and 5 with
workspace.planar_ik, keeps the elbow solution closest to the previous point,
sets joint 1 to atan2(y, x) and joints 4 and 6 to 0, and checks the joint
limits of workspace.joint_limits. Collisions are not checked.

Usage:
    python hardware/tools/suture_path.py                       # default incision, CSV and figure
    python hardware/tools/suture_path.py --length 40 --depth 4 --surface-z 60
    python hardware/tools/suture_path.py --pen --csv out/path_pen.csv
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

HARDWARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HARDWARE / "kinematics"))
import ned_fk  # noqa: E402
import workspace as ws  # noqa: E402

ROOT = HARDWARE.parent

# LinearPatternGenerator defaults (team package) and desenho_caneta.py Config
SPACING_MM = 5.0
MARGIN_MM = 3.0
ENTRY_OFFSET_MM = 4.0
CENTER_MM = (240.0, 0.0)        # desenho_caneta.py Config.center
LENGTH_MM = 60.0                # desenho_caneta.py Config.incision_default
TRAVEL_CLEAR_MM = 15.0          # desenho_caneta.py Config.travel_clear_mm
TOUCH_CLEAR_MM = 8.0            # desenho_caneta.py Config.touch_clear_mm
PRESS_MM = 0.5                  # desenho_caneta.py Config.press_mm
STEP_MM = 1.0                   # desenho_caneta.py Config.traj_step_mm
# Values of this example, not from the robot or the pad
SURFACE_Z_MM = 50.0             # height of the pad surface in the base frame
DEPTH_MM = 3.0                  # depth of the needle pass under the surface


def stitch_points(center=CENTER_MM, length=LENGTH_MM, spacing=SPACING_MM, margin=MARGIN_MM,
                  offset=ENTRY_OFFSET_MM):
    """Entry (+x side) and exit (-x side) points (x, y) [mm] of each stitch along an incision on y."""
    cx, cy = center
    usable = length - 2.0 * margin
    if usable < 0:
        return []
    n = int(usable // spacing) + 1
    y0 = cy - length / 2.0 + margin
    return [((cx + offset, y0 + i * spacing), (cx - offset, y0 + i * spacing)) for i in range(n)]


def line(p0, p1, step=STEP_MM):
    """Points from p0 to p1 (excluded) every `step` mm or less."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step - 1e-9)))
    return [p0 + (p1 - p0) * k / n for k in range(n)]


def arc_geometry(half_bite, depth):
    """Radius of the needle arc and height of its centre above the lowest point [mm]."""
    radius = (half_bite ** 2 + depth ** 2) / (2.0 * depth)
    return radius, radius


def needle_arc(entry, exit_, surface_z, depth, step=STEP_MM):
    """Points of the circular arc from entry to exit (excluded) under the surface, lowest point `depth` below."""
    entry, exit_ = np.asarray(entry, float), np.asarray(exit_, float)
    mid = 0.5 * (entry + exit_)
    half = 0.5 * np.linalg.norm(exit_ - entry)
    u = (exit_ - entry) / (2.0 * half)
    radius, _ = arc_geometry(half, depth)
    zc = surface_z - depth + radius                    # centre height
    a0 = np.arctan2(surface_z - zc, -half)             # angle of the entry seen from the centre
    a1 = np.arctan2(surface_z - zc, half)              # angle of the exit
    # the arc goes through the bottom (angle -pi/2): from a0 down to a1 the long way if needed
    if a0 > 0:
        a0 -= 2 * np.pi
    sweep = a1 - a0
    n = max(1, int(np.ceil(abs(sweep) * radius / step - 1e-9)))
    pts = []
    for k in range(n):
        a = a0 + sweep * k / n
        s = radius * np.cos(a)
        z = zc + radius * np.sin(a)
        xy = mid + u * s
        pts.append(np.array([xy[0], xy[1], z]))
    return pts


def build_path(center=CENTER_MM, length=LENGTH_MM, surface_z=SURFACE_Z_MM, depth=DEPTH_MM, pen=False,
               step=STEP_MM):
    """Waypoints of the running suture: list of (x, y, z) [mm], segment name and stitch number."""
    pts = stitch_points(center, length)
    if not pts:
        return [], pts
    travel = surface_z + TRAVEL_CLEAR_MM
    clear = surface_z + TOUCH_CLEAR_MM
    out = []

    def add(points, segment, stitch):
        for p in points:
            out.append((np.asarray(p, float), segment, stitch))

    e0 = pts[0][0]
    add(line((*e0, travel), (*e0, clear), step), "approach", 1)
    for i, (entry, exit_) in enumerate(pts, start=1):
        add(line((*entry, clear), (*entry, surface_z), step), "descent", i)
        if pen:
            z_pen = surface_z - PRESS_MM
            add(line((*entry, surface_z), (*entry, z_pen), step), "descent", i)
            add(line((*entry, z_pen), (*exit_, z_pen), step), "pass", i)
            add(line((*exit_, z_pen), (*exit_, surface_z), step), "lift", i)
        else:
            add(needle_arc(entry, exit_, surface_z, depth, step), "pass", i)
        add(line((*exit_, surface_z), (*exit_, clear), step), "lift", i)
        if i < len(pts):
            nxt = pts[i][0]
            add(line((*exit_, clear), (*nxt, clear), step), "over the top", i)
    last = pts[-1][1]
    add(line((*last, clear), (*last, travel), step), "retreat", len(pts))
    out.append((np.array([*last, travel]), "retreat", len(pts)))
    return out, pts


def solve_joints(path, pitch=ws.PITCH, tool_mm=None):
    """Joint angles of every waypoint and a flag that is True when the point is reachable.

    Joint 1 points the arm at the waypoint, joints 4 and 6 stay at 0 and the
    elbow solution is the one closest to the previous waypoint.
    """
    lim = ws.joint_limits()
    joints = np.full((len(path), 6), np.nan)
    ok = np.zeros(len(path), bool)
    prev = None
    for k, (p, _, _) in enumerate(path):
        x, y, z = p / 1000.0
        q1 = np.arctan2(y, x)
        q, good = ws.planar_ik(np.hypot(x, y), z, pitch, tool_mm)
        cands = [(float(q[s, 0]), float(q[s, 1]), float(q[s, 2])) for s in range(2) if bool(good[s])]
        if not cands or not (lim[0][0] <= q1 <= lim[0][1]):
            prev = None
            continue
        if prev is None:
            best = cands[0]
        else:
            best = min(cands, key=lambda c: np.abs(np.array(c) - prev).max())
        prev = np.array(best)
        joints[k] = [q1, best[0], best[1], 0.0, best[2], 0.0]
        ok[k] = True
    return joints, ok


def tip_from_joints(q, tool_mm=None):
    """Pen tip [mm] from the six joint chain of ned_fk and the tool length of workspace.py."""
    tool = (ws.tool_length_mm() if tool_mm is None else tool_mm) / 1000.0
    t = ned_fk.frames(list(q))[-1]
    return (t[:3, 3] + tool * t[:3, 0]) * 1000.0


def summary(path, pts, joints, ok):
    xyz = np.array([p for p, _, _ in path])
    seg = np.array([s for _, s, _ in path])
    d = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    lengths = {}
    for name in ("approach", "descent", "pass", "lift", "over the top", "retreat"):
        lengths[name] = float(d[seg[:-1] == name].sum())
    # thread: under the surface along the passes, on the surface from each exit to the next entry
    over = sum(float(np.linalg.norm(np.subtract(pts[i + 1][0], pts[i][1]))) for i in range(len(pts) - 1))
    steps = np.abs(np.diff(joints, axis=0))
    any_ok = bool(ok.any())
    return {
        "stitches": len(pts), "waypoints": len(path), "reachable": int(ok.sum()),
        "lengths": lengths, "path_length": float(d.sum()),
        "thread_under": lengths["pass"], "thread_over": over,
        "min_z": float(xyz[:, 2].min()),
        "joint_min": np.nanmin(joints, axis=0) if any_ok else np.full(6, np.nan),
        "joint_max": np.nanmax(joints, axis=0) if any_ok else np.full(6, np.nan),
        "max_joint_step": np.nanmax(steps, axis=0) if any_ok and np.isfinite(steps).any() else np.full(6, np.nan),
    }


def write_csv(path_csv, path, joints, ok):
    path_csv = Path(path_csv)
    path_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(path_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["index", "segment", "stitch", "x_mm", "y_mm", "z_mm", "roll", "pitch", "yaw",
                    "reachable", "q1", "q2", "q3", "q4", "q5", "q6"])
        for k, ((p, segment, stitch), q, good) in enumerate(zip(path, joints, ok)):
            yaw = np.arctan2(p[1], p[0])
            w.writerow([k, segment, stitch, f"{p[0]:.3f}", f"{p[1]:.3f}", f"{p[2]:.3f}", "0.0",
                        f"{ws.PITCH:.4f}", f"{yaw:.5f}", int(good)] + [f"{v:.5f}" for v in q])


def make_figure(fig_path, path, pts, joints, surface_z, depth, pen):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    xyz = np.array([p for p, _, _ in path])
    colors = {"pass": "#c0392b", "over the top": "#2f6db3", "descent": "#8a8a8a", "lift": "#8a8a8a",
              "approach": "#bbbbbb", "retreat": "#bbbbbb"}
    fig = plt.figure(figsize=(13, 4.6), dpi=130)
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1.0, 1.2])

    ax = fig.add_subplot(gs[0, 0])
    ys = [e[1] for e, _ in pts]
    cx = 0.5 * (pts[0][0][0] + pts[0][1][0])
    y_lo = ys[0] - MARGIN_MM
    y_hi = y_lo + (len(ys) - 1) * SPACING_MM + 2 * MARGIN_MM
    ax.plot([cx, cx], [y_lo, y_hi], color="#444444", lw=2.0, label="incision")
    for (e, x) in pts:
        ax.plot([e[0], x[0]], [e[1], x[1]], color=colors["pass"], lw=1.6, ls="--")
    for i in range(len(pts) - 1):
        ax.plot([pts[i][1][0], pts[i + 1][0][0]], [pts[i][1][1], pts[i + 1][0][1]], color=colors["over the top"], lw=1.4)
    ax.plot([], [], color=colors["pass"], ls="--", label="needle pass (under the surface)")
    ax.plot([], [], color=colors["over the top"], label="thread over the top")
    ax.scatter([e[0] for e, _ in pts], ys, s=14, color="#2e8b57", zorder=3, label="entry")
    ax.scatter([x[0] for _, x in pts], ys, s=14, color="#d9822b", zorder=3, label="exit")
    ax.set_aspect("equal")
    ax.set_xlim(cx - 12, cx + 40)
    ax.set_xlabel("x [mm] (base frame)")
    ax.set_ylabel("y [mm]")
    ax.set_title("Top view", fontsize=9)
    ax.legend(fontsize=6.5, frameon=False, loc="center right")

    ax = fig.add_subplot(gs[0, 1])
    for name in ("descent", "pass", "lift"):
        sel = [p for p, s, st in path if st == 1 and s == name]
        if sel:
            a = np.array(sel)
            ax.plot(a[:, 0], a[:, 2], color=colors[name], lw=1.6 if name == "pass" else 1.0,
                    marker="o", ms=2.2, label=name)
    ax.axhline(surface_z, color="#444444", lw=0.8, ls=":", label="surface")
    ax.set_aspect("equal")
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("z [mm]")
    title = "Pen version of stitch 1 (section across the incision)" if pen else \
        f"Needle pass of stitch 1, depth {depth:g} mm (section across the incision)"
    ax.set_title(title, fontsize=9)
    ax.legend(fontsize=7, frameon=False, loc="upper right")

    ax = fig.add_subplot(gs[0, 2])
    names = ["q1", "q2", "q3", "q5"]
    for j, name, c in zip((0, 1, 2, 4), names, ("#2f6db3", "#2e8b57", "#c0392b", "#d9822b")):
        ax.plot(np.arange(len(path)), joints[:, j], color=c, lw=1.1, label=name)
    ax.set_xlabel("Waypoint")
    ax.set_ylabel("Joint angle [rad]")
    ax.set_title("Joint angles along the path (q4 = q6 = 0)", fontsize=9)
    ax.legend(fontsize=7, frameon=False, ncol=4, loc="lower center")
    for a in fig.axes:
        a.tick_params(labelsize=8)
        for side in ("top", "right"):
            a.spines[side].set_visible(False)
    kind = "pen version" if pen else "concept"
    fig.suptitle(f"Running suture path over a straight incision, {kind} (simulation only, not run on the robot)",
                 fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig_path = Path(fig_path)
    fig_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(fig_path)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--center", type=float, nargs=2, default=CENTER_MM, metavar=("X", "Y"),
                        help="middle of the incision in the base frame [mm]")
    parser.add_argument("--length", type=float, default=LENGTH_MM, help="incision length along y [mm]")
    parser.add_argument("--surface-z", type=float, default=SURFACE_Z_MM, help="height of the surface [mm]")
    parser.add_argument("--depth", type=float, default=DEPTH_MM, help="depth of the needle pass [mm]")
    parser.add_argument("--pen", action="store_true", help="straight pass at the pen press depth")
    parser.add_argument("--csv", default=None, help="waypoint file (default: no file)")
    parser.add_argument("--figure", default=None, help="figure file (default: no figure)")
    args = parser.parse_args(argv)
    if args.depth <= 0:
        parser.error("--depth must be positive")

    path, pts = build_path(tuple(args.center), args.length, args.surface_z, args.depth, args.pen)
    if not path:
        print("incision too short for one stitch")
        return 1
    joints, ok = solve_joints(path)
    s = summary(path, pts, joints, ok)
    radius, _ = arc_geometry(ENTRY_OFFSET_MM, args.depth)
    mode = "pen version, straight pass" if args.pen else f"needle arc of radius {radius:.2f} mm, depth {args.depth:g} mm"
    print(f"incision {args.length:g} mm along y at ({args.center[0]:g}, {args.center[1]:g}) mm, "
          f"surface z = {args.surface_z:g} mm; {mode}")
    print(f"stitches: {s['stitches']}, waypoints: {s['waypoints']}, reachable: {s['reachable']}")
    print("path length [mm]: " + ", ".join(f"{k} {v:.1f}" for k, v in s["lengths"].items())
          + f", total {s['path_length']:.1f}")
    if not args.pen:
        print(f"thread: {s['thread_under']:.1f} mm under the surface, {s['thread_over']:.1f} mm over the top")
    print(f"lowest point of the tip: z = {s['min_z']:.2f} mm")
    if s["reachable"] < s["waypoints"]:
        print(f"{s['waypoints'] - s['reachable']} waypoints out of reach with the pen orientation and joint limits")
    if s["reachable"]:
        for j in (0, 1, 2, 4):
            print(f"  q{j + 1}: {s['joint_min'][j]:+.3f} to {s['joint_max'][j]:+.3f} rad, "
                  f"largest step between waypoints {s['max_joint_step'][j]:.4f} rad")
    if args.csv:
        write_csv(args.csv, path, joints, ok)
        print(f"wrote {args.csv}")
    if args.figure:
        make_figure(args.figure, path, pts, joints, args.surface_z, args.depth, args.pen)
        print(f"wrote {args.figure}")
    return 0 if s["reachable"] == s["waypoints"] else 2


if __name__ == "__main__":
    sys.exit(main())
