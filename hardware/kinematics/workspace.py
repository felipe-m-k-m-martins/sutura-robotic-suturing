"""Reachable area of the pen tip on a horizontal plane, Niryo Ned (Ned 1) with the pen holder.

Simulation and analysis tool only: it computes geometry from the URDF and
the CAD model and does not talk to the robot. Nothing here was measured on
the arm.

Pen orientation: the one of desenho_caneta.py (Config.roll = 0,
Config.pitch = 1.50 rad, yaw = atan2(y, x)). With roll 0 and the yaw
pointing away from the base, joints 4 and 6 stay at 0, the arm moves in the
vertical plane through joint 1, and the tool pitch is -(q2 + q3 + q5).

Pen tip position: the pen lies on the approach axis of the gripper (x axis
of tool_link), so the tip is at tool_link + L * x_tool, with

    L = gripper TCP distance + holder length + pen length out of the holder.

- Gripper TCP distance: 85 mm, the translation of the Standard gripper
  (Gripper 1, ID 11) in the tool_list parameter of the Niryo tools
  commander documentation:
  https://niryorobotics.github.io/ned_ros/packages/high_level/niryo_robot_tools_commander.html
  It is used here as the position of the end faces of the fingers, where
  the holder halves are screwed; that distance was not measured on the
  gripper.
- Holder length: 115 mm, from hardware/cad/pen-holder.step (see
  step_measurements below). The pen channel is centred between the two
  M3 holes and each half has a 1 mm gap to the middle plane, so the pen
  axis lies on the gripper axis.
- Pen length out of the holder: not in the CAD model and not measured;
  20 mm by default, a command line option.

For each point of a (radius, height) grid the script places the tool_link
and joint 5 from the tip and the pitch, solves the two link problem of
joints 2 and 3 in closed form (both elbow solutions), and keeps the point
when q2, q3 and q5 are inside the joint limits. The limits are the tighter
of the URDF limits (ned_fk.NED) and the table of desenho_caneta.py
(Config.joint_limits). The reachable area on a plane at height z is then
the set of radii reachable at that height, swept by joint 1 within its
limits. Collisions of the arm, the gripper or the pen with the table are not
checked.

Usage:
    python hardware/kinematics/workspace.py                     # table and figure
    python hardware/kinematics/workspace.py --pen-out 30 --pitch 1.5708
    python hardware/kinematics/workspace.py --from-step         # reread the holder from the STEP (needs OCP)
"""
import argparse
import sys
from math import pi
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ned_fk  # noqa: E402

HARDWARE = Path(__file__).resolve().parents[1]
STEP_FILE = HARDWARE / "cad" / "pen-holder.step"

GRIPPER_TCP_MM = 85.0      # Standard gripper (ID 11), Niryo tools commander tool_list
HOLDER_LENGTH_MM = 115.0   # pen-holder.step, length along the pen axis
PEN_OUT_MM = 20.0          # assumed, not measured
PITCH = 1.50               # desenho_caneta.py Config.pitch [rad]

# Drawing area of desenho_caneta.py (Config.area_x, Config.area_y), pen tip in the base frame [mm]
DRAW_X = (180.0, 300.0)
DRAW_Y = (-90.0, 90.0)

# Lengths of the Ned URDF in the vertical plane of the arm [m], with all joints at 0 (x forward, z up)
SHOULDER_Z = 0.1065 + 0.065            # base to joint 2
ARM = (0.012, 0.221)                   # joint 2 to joint 3
FOREARM = (0.047 + 0.188, 0.0325)      # joint 3 to joint 5
HAND = (0.0197 + 0.0215, 0.00925)      # joint 5 to tool_link

# Joint limits of desenho_caneta.py Config.joint_limits [rad]
SCRIPT_LIMITS = [(-2.80, 2.80), (-1.73, 0.60), (-1.30, 1.39), (-1.99, 1.99), (-1.82, 1.82), (-2.43, 2.43)]


def joint_limits():
    """Tighter of the URDF limits and the limits of desenho_caneta.py [rad]."""
    out = []
    for (lo_d, hi_d), (lo_s, hi_s) in zip(ned_fk.NED["limits_deg"], SCRIPT_LIMITS):
        out.append((max(np.radians(lo_d), lo_s), min(np.radians(hi_d), hi_s)))
    return out


def rot(v, a):
    """Rotate (x, z) vectors by the angle a, same sense as the joint rotations in the arm plane."""
    c, s = np.cos(a), np.sin(a)
    return v[0] * c - v[1] * s, v[0] * s + v[1] * c


def planar_fk(q2, q3, q5):
    """tool_link (x, z) [m] and pitch [rad] in the arm plane for joints 1, 4 and 6 at 0."""
    a = rot(ARM, q2)
    f = rot(FOREARM, q2 + q3)
    h = rot(HAND, q2 + q3 + q5)
    return a[0] + f[0] + h[0], SHOULDER_Z + a[1] + f[1] + h[1], -(q2 + q3 + q5)


def wrap(a):
    return (a + pi) % (2 * pi) - pi


def tool_length_mm(pen_out=PEN_OUT_MM, holder=HOLDER_LENGTH_MM, gripper=GRIPPER_TCP_MM):
    return gripper + holder + pen_out


def planar_ik(rho, z, pitch=PITCH, tool_mm=None):
    """Joint solutions (q2, q3, q5) that put the pen tip at radius rho and height z [m].

    Returns an array of shape (2, 3, ...) with the two elbow solutions and a
    boolean array (2, ...) that is True where the solution exists and is
    inside the joint limits.
    """
    tool = (tool_length_mm() if tool_mm is None else tool_mm) / 1000.0
    rho, z = np.broadcast_arrays(np.asarray(rho, float), np.asarray(z, float))
    # tool_link from the tip: the pen points along the tool x axis, (cos p, -sin p) in the arm plane.
    tx = rho - tool * np.cos(pitch)
    tz = z + tool * np.sin(pitch)
    hx, hz = rot(HAND, -pitch)
    wx, wz = tx - hx, tz - hz - SHOULDER_Z          # joint 5 relative to joint 2
    a, f = np.hypot(*ARM), np.hypot(*FOREARM)
    alpha_a, alpha_f = np.arctan2(ARM[1], ARM[0]), np.arctan2(FOREARM[1], FOREARM[0])
    d = np.hypot(wx, wz)
    cos_in = (a * a + d * d - f * f) / (2 * a * np.maximum(d, 1e-12))
    exists = np.abs(cos_in) <= 1.0
    inner = np.arccos(np.clip(cos_in, -1.0, 1.0))
    base = np.arctan2(wz, wx)
    lim = joint_limits()
    sols, ok = [], []
    for sign in (1.0, -1.0):
        phi_a = base + sign * inner                   # direction of joint 2 to joint 3
        jx, jz = wx - a * np.cos(phi_a), wz - a * np.sin(phi_a)
        phi_f = np.arctan2(jz, jx)                    # direction of joint 3 to joint 5
        q2 = wrap(phi_a - alpha_a)
        q3 = wrap(phi_f - alpha_f - (phi_a - alpha_a))
        q5 = wrap(-pitch - q2 - q3)
        good = exists.copy()
        for q, (lo, hi) in zip((q2, q3, q5), (lim[1], lim[2], lim[4])):
            good &= (q >= lo - 1e-9) & (q <= hi + 1e-9)
        sols.append(np.stack([q2, q3, q5]))
        ok.append(good)
    return np.stack(sols), np.stack(ok)


def reach_map(pitch=PITCH, tool_mm=None, rho_mm=(0.0, 500.0), z_mm=(-150.0, 450.0), step_mm=1.0):
    """Boolean map of the reachable (radius, height) points of the pen tip in the arm plane."""
    rho = np.arange(rho_mm[0], rho_mm[1] + step_mm / 2, step_mm)
    z = np.arange(z_mm[0], z_mm[1] + step_mm / 2, step_mm)
    R, Z = np.meshgrid(rho, z)
    _, ok = planar_ik(R / 1000.0, Z / 1000.0, pitch, tool_mm)
    return rho, z, ok.any(axis=0)


def intervals(rho, row):
    """Contiguous reachable radius intervals [(rho_min, rho_max)] of one row of the reach map."""
    out, start = [], None
    for r, v in zip(rho, row):
        if v and start is None:
            start = r
        if not v and start is not None:
            out.append((start, prev))
            start = None
        prev = r
    if start is not None:
        out.append((start, prev))
    return out


def plane_area_cm2(ivals):
    """Area swept by joint 1 within its limits for the given radius intervals [cm^2]."""
    lo, hi = joint_limits()[0]
    return sum(0.5 * (hi - lo) * (b * b - a * a) for a, b in ivals) / 100.0


def drawing_area_reachable(ivals):
    """True if every point of the drawing area of desenho_caneta.py lies in one reachable interval."""
    r_min = DRAW_X[0]
    r_max = np.hypot(DRAW_X[1], max(abs(DRAW_Y[0]), abs(DRAW_Y[1])))
    ang = np.degrees(np.arctan2(max(abs(DRAW_Y[0]), abs(DRAW_Y[1])), DRAW_X[0]))
    j1 = np.degrees(joint_limits()[0][1])
    return ang <= j1 and any(a <= r_min and r_max <= b for a, b in ivals)


def check_with_fk(rho, z, pitch=PITCH, tool_mm=None, yaw=0.0):
    """Joints, pen tip [m] and tool rotation matrix from the 6-joint chain of ned_fk, for the first valid solution.

    Returns None when no solution is inside the limits.
    """
    tool = (tool_length_mm() if tool_mm is None else tool_mm) / 1000.0
    q, ok = planar_ik(rho, z, pitch, tool_mm)
    for k in range(2):
        if ok[k]:
            q2, q3, q5 = (float(v) for v in q[k])
            joints = [yaw, q2, q3, 0.0, q5, 0.0]
            t = ned_fk.frames(joints)[-1]
            tip = t[:3, 3] + tool * t[:3, 0]
            return joints, tip, t[:3, :3]
    return None


def step_measurements(path=STEP_FILE):
    """Read the pen holder dimensions from the STEP file (needs the OCP package of cadquery)."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepBndLib import BRepBndLib
    from OCP.Bnd import Bnd_Box
    from OCP.GeomAbs import GeomAbs_Cylinder
    from OCP.STEPControl import STEPControl_Reader
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    reader = STEPControl_Reader()
    reader.ReadFile(str(path))
    reader.TransferRoots()
    shape = reader.OneShape()
    box = Bnd_Box()
    BRepBndLib.Add_s(shape, box)
    lo, hi = box.CornerMin(), box.CornerMax()
    size = (hi.X() - lo.X(), hi.Y() - lo.Y(), hi.Z() - lo.Z())
    cylinders = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        surf = BRepAdaptor_Surface(TopoDS.Face(exp.Current()))
        if surf.GetType() == GeomAbs_Cylinder:
            c = surf.Cylinder()
            loc, d = c.Axis().Location(), c.Axis().Direction()
            cylinders.append((round(c.Radius(), 3), round(loc.X(), 3), round(loc.Z(), 3),
                              (round(d.X(), 3), round(d.Y(), 3), round(d.Z(), 3))))
        exp.Next()
    along_y = [c for c in cylinders if abs(abs(c[3][1]) - 1.0) < 1e-6]
    # The pen channel is the smallest cylinder on the axis x = z = 0 (the larger one is the outer surface).
    channel = min((c for c in along_y if abs(c[1]) < 1e-6 and abs(c[2]) < 1e-6), key=lambda c: c[0])
    holes = sorted({(c[1], c[2]) for c in along_y if c[0] < 2.0})
    return {
        "size_mm": tuple(round(v, 2) for v in size),
        "length_mm": round(size[1], 2),
        "channel_radius_mm": channel[0],
        "mating_face_gap_mm": round(-hi.Z(), 2),
        "screw_holes_mm": holes,
    }


def make_figure(path, rho, z, reach, rows, pitch, tool_mm):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Wedge

    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(12.5, 5.6), dpi=130,
                                   gridspec_kw={"width_ratios": [1.0, 1.15]})
    ax0.imshow(reach, origin="lower", extent=[rho[0], rho[-1], z[0], z[-1]], cmap="Blues",
               vmin=0, vmax=1.6, aspect="equal", interpolation="nearest")
    colors = ["#c0392b", "#1f4e79", "#2e8b57"]
    for (zh, ivals), col in zip(rows, colors):
        for a, b in ivals:
            ax0.plot([a, b], [zh, zh], color=col, lw=2.0)
    ax0.axvspan(DRAW_X[0], np.hypot(DRAW_X[1], DRAW_Y[1]), color="#f0b400", alpha=0.18, lw=0)
    ax0.axhline(0, color="#222222", lw=0.8)
    ax0.set_xlim(0, 500)
    ax0.set_ylim(-150, 450)
    ax0.set_xlabel("radius from the base axis [mm]")
    ax0.set_ylabel("height of the pen tip [mm] (z = 0: bottom of the base)")
    ax0.set_title(f"Reachable pen tip positions in the arm plane\npitch {pitch:.2f} rad, tool length {tool_mm:.0f} mm; "
                  "yellow: radii of the drawing area", fontsize=9)
    ax0.grid(color="#e5e5e5", lw=0.5)

    lo, hi = joint_limits()[0]
    for (zh, ivals), col in zip(rows, colors):
        for a, b in ivals:
            ax1.add_patch(Wedge((0, 0), b, np.degrees(lo), np.degrees(hi), width=b - a, facecolor=col, alpha=0.18,
                                edgecolor=col, lw=1.0, label=f"z = {zh:.0f} mm: {plane_area_cm2(ivals):.0f} cm^2"))
    ax1.add_patch(Rectangle((DRAW_X[0], DRAW_Y[0]), DRAW_X[1] - DRAW_X[0], DRAW_Y[1] - DRAW_Y[0],
                            facecolor="none", edgecolor="#b07800", lw=1.4, label="drawing area of desenho_caneta.py"))
    ax1.plot(0, 0, "k+", ms=10)
    ax1.set_aspect("equal")
    ax1.set_xlim(-480, 480)
    ax1.set_ylim(-480, 480)
    ax1.set_xlabel("x [mm]")
    ax1.set_ylabel("y [mm]")
    ax1.set_title("Reachable area of the pen tip on three horizontal planes (top view)", fontsize=9)
    ax1.legend(fontsize=7.5, loc="lower left", frameon=False)
    ax1.grid(color="#e5e5e5", lw=0.5)
    fig.suptitle("Niryo Ned with the pen holder: geometry from the URDF and the STEP model, not measured on the robot",
                 fontsize=10)
    fig.tight_layout()
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Reachable area of the pen tip of the Ned with the pen holder.")
    parser.add_argument("--pen-out", type=float, default=PEN_OUT_MM, help="pen length out of the holder [mm]")
    parser.add_argument("--pitch", type=float, default=PITCH, help="tool pitch [rad] (default: desenho_caneta.py)")
    parser.add_argument("--heights", type=float, nargs="+", default=[0.0, 50.0, 100.0],
                        help="heights of the planes in the table and the figure [mm]")
    parser.add_argument("--figure", help="write the figure to this PNG file")
    parser.add_argument("--from-step", action="store_true", help="read the holder length from the STEP file")
    args = parser.parse_args(argv)

    holder = HOLDER_LENGTH_MM
    if args.from_step:
        m = step_measurements()
        print(f"pen-holder.step: bounding box {m['size_mm']} mm, length along the pen {m['length_mm']} mm, "
              f"channel radius {m['channel_radius_mm']} mm, gap to the middle plane {m['mating_face_gap_mm']} mm, "
              f"M3 holes at (x, z) {m['screw_holes_mm']} mm")
        holder = m["length_mm"]
    tool = tool_length_mm(args.pen_out, holder)
    print(f"tool length: {GRIPPER_TCP_MM:.0f} (gripper TCP) + {holder:.0f} (holder) + {args.pen_out:.0f} (pen out) "
          f"= {tool:.0f} mm, pitch {args.pitch:.3f} rad")

    rho, z, reach = reach_map(args.pitch, tool)
    rows = []
    print("\nheight [mm]  reachable radius [mm]     area [cm^2]  drawing area inside")
    for zh in args.heights:
        k = int(np.argmin(np.abs(z - zh)))
        ivals = intervals(rho, reach[k])
        rows.append((zh, ivals))
        txt = ", ".join(f"{a:.0f} to {b:.0f}" for a, b in ivals) or "none"
        print(f"{zh:11.0f}  {txt:24s}  {plane_area_cm2(ivals):11.0f}  "
              f"{'yes' if drawing_area_reachable(ivals) else 'no'}")
    full = [zh for zh, row in zip(z, reach) if drawing_area_reachable(intervals(rho, row))]
    if full:
        lowest = "the bottom of the grid" if min(full) <= z[0] else f"{min(full):.0f} mm"
        print(f"\nthe whole drawing area is reachable for tip heights from {lowest} ({z[0]:.0f} mm) "
              f"up to {max(full):.0f} mm")
    else:
        print("\nthe whole drawing area is not reachable at any height")
    if args.figure:
        make_figure(args.figure, rho, z, reach, rows, args.pitch, tool)
        print(f"figure written to {args.figure}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
