"""Dimensions of the pen holder read from hardware/cad/pen-holder.step.

The STEP file is read with OCP (the OpenCASCADE bindings of cadquery) and the
dimensions are taken from the exact surfaces of the model: planes, cylinders
and cones, with their positions and limits. Nothing here is measured on the
printed part.

Coordinates are the ones of the STEP file, in mm: y along the pen, from the
end of the clamping block (y = 0) to the free end of the channel (y = 115);
z = 0 on the pen axis, with the part below it; x across.

Usage (from the repository root):

    python hardware/cad/pen_holder_dimensions.py                  # prints the dimensions
    python hardware/cad/pen_holder_dimensions.py --figure images/pen-holder-views.png

Needs numpy, matplotlib and cadquery-ocp (pip install cadquery-ocp).
"""
import argparse
import math
from pathlib import Path

import numpy as np

STEP_FILE = Path(__file__).resolve().parent / "pen-holder.step"


def load_shape(path=STEP_FILE):
    from OCP.STEPControl import STEPControl_Reader

    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != 1:
        raise RuntimeError(f"cannot read {path}")
    reader.TransferRoots()
    return reader.OneShape()


def _box(shape, optimal=True):
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib

    box = Bnd_Box()
    if optimal:
        BRepBndLib.AddOptimal_s(shape, box, False, False)
    else:
        BRepBndLib.Add_s(shape, box)
    lo, hi = box.CornerMin(), box.CornerMax()
    return np.array([lo.X(), lo.Y(), lo.Z()]), np.array([hi.X(), hi.Y(), hi.Z()])


def faces(shape):
    """One dictionary per face: type, extent and the parameters of planes, cylinders and cones."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepGProp import BRepGProp
    from OCP.GeomAbs import GeomAbs_Cone, GeomAbs_Cylinder, GeomAbs_Plane
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_FACE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    out = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        surf = BRepAdaptor_Surface(face)
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        lo, hi = _box(face)
        lo, hi = np.round(lo, 6) + 0.0, np.round(hi, 6) + 0.0
        f = {"lo": lo, "hi": hi, "area": props.Mass()}
        kind = surf.GetType()
        if kind == GeomAbs_Plane:
            d = surf.Plane().Axis().Direction()
            f.update(type="plane", normal=np.round([d.X(), d.Y(), d.Z()], 6))
        elif kind == GeomAbs_Cylinder:
            c = surf.Cylinder()
            d, p = c.Axis().Direction(), c.Axis().Location()
            f.update(type="cylinder", radius=c.Radius(), axis=np.round([d.X(), d.Y(), d.Z()], 6),
                     point=np.array([p.X(), p.Y(), p.Z()]))
        elif kind == GeomAbs_Cone:
            c = surf.Cone()
            d, p = c.Axis().Direction(), c.Location()
            f.update(type="cone", radius=c.RefRadius(), semi_angle_deg=math.degrees(c.SemiAngle()),
                     axis=np.round([d.X(), d.Y(), d.Z()], 6), point=np.array([p.X(), p.Y(), p.Z()]))
        else:
            f.update(type="other")
        out.append(f)
        exp.Next()
    return out


def _along(axis, k):
    return abs(abs(axis[k]) - 1.0) < 1e-6


def measure(path=STEP_FILE):
    """Main dimensions of the pen holder [mm, cm^3, g]."""
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    from OCP.TopAbs import TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer

    shape = load_shape(path)
    n_solids = 0
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    while exp.More():
        n_solids += 1
        exp.Next()
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    volume = props.Mass()
    sprops = GProp_GProps()
    BRepGProp.SurfaceProperties_s(shape, sprops)
    lo, hi = _box(shape, optimal=True)
    lo_loose, hi_loose = _box(shape, optimal=False)
    fs = faces(shape)

    cyl_y = [f for f in fs if f["type"] == "cylinder" and _along(f["axis"], 1)]
    on_axis = [f for f in cyl_y if abs(f["point"][0]) < 1e-6 and abs(f["point"][2]) < 1e-6]
    channel = min(on_axis, key=lambda f: f["radius"])
    outer = max(on_axis, key=lambda f: f["radius"])
    holes = {}
    for f in cyl_y:
        if any(f is g for g in on_axis):
            continue
        key = (round(f["point"][0], 2), round(f["point"][2], 2), round(f["radius"], 3))
        h = holes.setdefault(key, {"x": key[0], "z": key[1], "diameter": 2 * f["radius"],
                                   "y0": f["lo"][1], "y1": f["hi"][1]})
        h["y0"], h["y1"] = min(h["y0"], f["lo"][1]), max(h["y1"], f["hi"][1])
    holes = sorted(holes.values(), key=lambda h: (h["x"], h["diameter"]))

    planes = [f for f in fs if f["type"] == "plane"]
    side = [f for f in planes if _along(f["normal"], 0)]
    horiz = [f for f in planes if _along(f["normal"], 2)]
    across = [f for f in planes if _along(f["normal"], 1)]
    mating = max(horiz, key=lambda f: f["hi"][2])
    bottom = min(horiz, key=lambda f: f["lo"][2])
    step = [f for f in horiz if f is not mating and f is not bottom][0]
    fillet = [f for f in fs if f["type"] == "cylinder" and _along(f["axis"], 0)][0]
    cones = [f for f in fs if f["type"] == "cone"]
    block_end = channel["lo"][1]
    half_width = max(f["lo"][0] for f in side)
    full_width = [f for f in across if f["hi"][0] - f["lo"][0] > 2 * half_width - 1e-3]
    upper_front = min((f for f in full_width if 1e-6 < f["lo"][1] < block_end - 1e-6), key=lambda f: f["lo"][1])

    holes_small = [h for h in holes if h["diameter"] < 4]
    holes_large = [h for h in holes if h["diameter"] >= 4]
    return {
        "solids": n_solids,
        "volume_cm3": volume / 1000.0,
        "area_cm2": sprops.Mass() / 100.0,
        "box_lo": lo, "box_hi": hi, "size": hi - lo,
        "loose_size": hi_loose - lo_loose,
        "width": max(f["lo"][0] for f in side) - min(f["lo"][0] for f in side),
        "length": hi[1] - lo[1],
        "mating_face_z": mating["hi"][2],
        "channel_radius": channel["radius"],
        "channel_y": (channel["lo"][1], channel["hi"][1]),
        "channel_depth": -channel["lo"][2],
        "outer_radius": outer["radius"],
        "wall_bottom": outer["radius"] - channel["radius"],
        "lip_width": (max(f["lo"][0] for f in side) - channel["hi"][0]),
        "block_length": block_end,
        "block_bottom_z": bottom["lo"][2],
        "block_bottom_y": (bottom["lo"][1], bottom["hi"][1]),
        "step_z": step["hi"][2],
        "step_y": (step["lo"][1], step["hi"][1]),
        "upper_front_y": upper_front["lo"][1],
        "fillet_radius": fillet["radius"],
        "cone_semi_angle_deg": cones[0]["semi_angle_deg"] if cones else float("nan"),
        "cone_y": (min(c["lo"][1] for c in cones), max(c["hi"][1] for c in cones)) if cones else None,
        "hole_x": sorted({h["x"] for h in holes}),
        "hole_z": holes[0]["z"],
        "hole_small_diameter": holes_small[0]["diameter"],
        "hole_small_y": (min(h["y0"] for h in holes_small), max(h["y1"] for h in holes_small)),
        "hole_large_diameter": holes_large[0]["diameter"],
        "hole_large_y": (min(h["y0"] for h in holes_large), max(h["y1"] for h in holes_large)),
        "faces": len(fs),
    }


def report(m):
    lines = [
        f"solids: {m['solids']}, faces: {m['faces']}",
        f"size (tight bounding box): {m['size'][0]:.2f} x {m['size'][1]:.2f} x {m['size'][2]:.2f} mm (x, y, z)",
        f"  from z = {m['box_lo'][2]:.2f} to {m['box_hi'][2]:.2f} mm",
        f"default OCP bounding box (BRepBndLib.Add, not tight): "
        f"{m['loose_size'][0]:.2f} x {m['loose_size'][1]:.2f} x {m['loose_size'][2]:.2f} mm",
        f"volume: {m['volume_cm3']:.2f} cm^3, surface area: {m['area_cm2']:.1f} cm^2",
        f"mating face: plane z = {m['mating_face_z']:.2f} mm, {-m['mating_face_z']:.2f} mm below the pen axis",
        f"pen channel: radius {m['channel_radius']:.2f} mm (diameter {2 * m['channel_radius']:.2f}), "
        f"y = {m['channel_y'][0]:.2f} to {m['channel_y'][1]:.2f} mm "
        f"(length {m['channel_y'][1] - m['channel_y'][0]:.2f}), depth below the axis {m['channel_depth']:.2f} mm",
        f"outer surface of the channel: radius {m['outer_radius']:.2f} mm, cut by the side faces "
        f"x = +/-{m['width'] / 2:.2f} mm; wall at the bottom {m['wall_bottom']:.2f} mm, "
        f"flat lips on the mating face {m['lip_width']:.2f} mm wide",
        f"clamping block: y = 0 to {m['block_length']:.2f} mm, bottom at z = {m['block_bottom_z']:.2f} mm "
        f"(flat from y = {m['block_bottom_y'][0]:.2f} to {m['block_bottom_y'][1]:.2f} mm)",
        f"  lower step: top at z = {m['step_z']:.2f} mm from y = {m['step_y'][0]:.2f} to {m['step_y'][1]:.2f} mm, "
        f"fillet radius {m['fillet_radius']:.2f} mm up to the face y = {m['upper_front_y']:.2f} mm",
        f"  conical transition to the channel: y = {m['cone_y'][0]:.2f} to {m['cone_y'][1]:.2f} mm, "
        f"half angle {m['cone_semi_angle_deg']:.2f} deg",
        f"screw holes along y at x = {', '.join(f'{x:+.2f}' for x in m['hole_x'])} mm, z = {m['hole_z']:.2f} mm "
        f"(centre spacing {m['hole_x'][-1] - m['hole_x'][0]:.2f} mm)",
        f"  diameter {m['hole_small_diameter']:.2f} mm from y = {m['hole_small_y'][0]:.2f} "
        f"to {m['hole_small_y'][1]:.2f} mm (end face of the block)",
        f"  diameter {m['hole_large_diameter']:.2f} mm from y = {m['hole_large_y'][0]:.2f} "
        f"to {m['hole_large_y'][1]:.2f} mm, open on the conical face",
    ]
    return "\n".join(lines)


def triangles(shape, deflection=0.05):
    """Triangles of a fine tessellation of the shape, oriented outwards."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, deflection, False, 0.15, True)
    tris = []
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        trsf = loc.Transformation()
        nodes = [tri.Node(i).Transformed(trsf) for i in range(1, tri.NbNodes() + 1)]
        pts = np.array([[p.X(), p.Y(), p.Z()] for p in nodes])
        for k in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(k).Get()
            t = pts[[a - 1, b - 1, c - 1]]
            if face.Orientation() == TopAbs_REVERSED:
                t = t[[0, 2, 1]]
            tris.append(t)
        exp.Next()
    return np.array(tris)


def section(shape, point, normal, n=60):
    """Polylines of the intersection of the shape with a plane."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
    from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS

    sec = BRepAlgoAPI_Section(shape, gp_Pln(gp_Pnt(*point), gp_Dir(*normal)))
    sec.Build()
    lines = []
    exp = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    while exp.More():
        c = BRepAdaptor_Curve(TopoDS.Edge(exp.Current()))
        us = np.linspace(c.FirstParameter(), c.LastParameter(), n)
        lines.append(np.array([[c.Value(u).X(), c.Value(u).Y(), c.Value(u).Z()] for u in us]))
        exp.Next()
    return lines


def _shaded_view(ax, tris, view, up, light=(0.35, -0.45, 0.82)):
    """Orthographic shaded view along -view (painter's algorithm on the triangles)."""
    view = np.asarray(view, float) / np.linalg.norm(view)
    up = np.asarray(up, float)
    right = np.cross(up, view)
    right /= np.linalg.norm(right)
    up = np.cross(view, right)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    front = n @ view > 1e-9
    t = tris[front]
    depth = (t @ view).mean(axis=1)
    order = np.argsort(depth)
    light = np.asarray(light) / np.linalg.norm(light)
    shade = 0.45 + 0.5 * np.clip(n[front] @ light, 0, 1)
    from matplotlib.collections import PolyCollection
    import matplotlib.pyplot as plt

    poly = np.stack([t @ right, t @ up], axis=-1)[order]
    colors = plt.cm.Blues(0.25 + 0.55 * shade[order])
    ax.add_collection(PolyCollection(poly, facecolors=colors, edgecolors=colors, linewidths=0.2))
    p = np.stack([tris.reshape(-1, 3) @ right, tris.reshape(-1, 3) @ up], axis=-1)
    ax.set_xlim(p[:, 0].min() - 3, p[:, 0].max() + 3)
    ax.set_ylim(p[:, 1].min() - 3, p[:, 1].max() + 3)
    ax.set_aspect("equal")


def _dim(ax, p0, p1, text, offset=(0, 0), color="#c0392b", fontsize=7):
    ax.annotate("", xy=p1, xytext=p0, arrowprops=dict(arrowstyle="<->", color=color, lw=0.7, shrinkA=0, shrinkB=0))
    mid = (np.asarray(p0) + np.asarray(p1)) / 2 + np.asarray(offset)
    ax.text(mid[0], mid[1], text, color=color, fontsize=fontsize, ha="center", va="center",
            bbox=dict(facecolor="white", edgecolor="none", pad=0.6, alpha=0.85))


def make_figure(path, m, shape=None):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    shape = load_shape() if shape is None else shape
    tris = triangles(shape)
    fig = plt.figure(figsize=(13, 6.6), dpi=130)
    gs = fig.add_gridspec(2, 3, width_ratios=[2.6, 1.0, 1.0], height_ratios=[1.0, 1.0])

    # Top view: looking at the mating face (from +z), y to the right.
    ax = fig.add_subplot(gs[0, 0])
    _shaded_view(ax, tris, view=(0, 0, 1), up=(-1, 0, 0))
    w = m["width"] / 2
    _dim(ax, (0, -w - 2.5), (m["length"], -w - 2.5), f"{m['length']:.0f}")
    _dim(ax, (m["length"] + 2.5, -w), (m["length"] + 2.5, w), f"{m['width']:.1f}", offset=(4.5, 0))
    _dim(ax, (m["channel_y"][0], w + 2.5), (m["length"], w + 2.5),
         f"channel {m['channel_y'][1] - m['channel_y'][0]:.0f}")
    _dim(ax, (0, w + 2.5), (m["block_length"], w + 2.5), f"{m['block_length']:.0f}")
    ax.set_ylim(-w - 6, w + 6)
    ax.set_xlim(-4, m["length"] + 10)
    ax.set_title("Top view, mating face (y along the pen, x across)", fontsize=9)
    ax.set_xlabel("y [mm]", fontsize=8)
    ax.set_ylabel("-x [mm]", fontsize=8)

    # Side section through the pen axis (x = 0) and through a screw hole.
    ax = fig.add_subplot(gs[1, 0])
    for x0, col, lab in ((0.0, "#1f4e79", "section x = 0 (pen axis)"),
                         (m["hole_x"][-1], "#2e8b57", f"section x = {m['hole_x'][-1]:.2f} (screw hole)")):
        for k, line in enumerate(section(shape, (x0, 0, 0), (1, 0, 0))):
            ax.plot(line[:, 1], line[:, 2], color=col, lw=1.0, label=lab if k == 0 else None)
    ax.axhline(0, color="#888888", lw=0.6, ls="-.")
    ax.text(m["length"] - 1, 0.6, "pen axis", fontsize=7, color="#666666", ha="right")
    _dim(ax, (m["length"] - 8, 0), (m["length"] - 8, -m["channel_radius"]), f"R{m['channel_radius']:.2f}",
         offset=(-7, 0))
    _dim(ax, (m["length"] - 25, 0), (m["length"] - 25, -m["outer_radius"]), f"R{m['outer_radius']:.0f}",
         offset=(-5, 0))
    _dim(ax, (-2.5, m["block_bottom_z"]), (-2.5, m["mating_face_z"]),
         f"{m['mating_face_z'] - m['block_bottom_z']:.2f}", offset=(-5, 0))
    _dim(ax, (m["hole_small_y"][0], m["hole_z"] - 5.5), (m["hole_small_y"][1], m["hole_z"] - 5.5), "", fontsize=6)
    ax.text(1.5, m["hole_z"] - 8.0, f"Ø{m['hole_small_diameter']:.1f}, {m['hole_small_y'][1]:.0f} deep",
            fontsize=7, color="#c0392b")
    ax.text(m["hole_large_y"][0] + 3, m["hole_z"] + 0.8, f"Ø{m['hole_large_diameter']:.1f}",
            fontsize=7, color="#c0392b")
    ax.set_aspect("equal")
    ax.set_xlim(-12, m["length"] + 4)
    ax.set_ylim(m["block_bottom_z"] - 11, 4)
    ax.set_xlabel("y [mm]", fontsize=8)
    ax.set_ylabel("z [mm]", fontsize=8)
    ax.legend(fontsize=7, frameon=False, loc="lower right")
    ax.set_title("Side sections", fontsize=9)

    # End view from the block (y = 0): screw holes.
    ax = fig.add_subplot(gs[0, 1])
    _shaded_view(ax, tris, view=(0, -1, 0), up=(0, 0, 1))
    _dim(ax, (m["hole_x"][0], m["hole_z"] - 4), (m["hole_x"][1], m["hole_z"] - 4),
         f"{m['hole_x'][1] - m['hole_x'][0]:.1f}")
    ax.set_title(f"End of the block (y = 0)\nholes Ø{m['hole_small_diameter']:.1f} at z = {m['hole_z']:.2f}",
                 fontsize=9)
    ax.set_xlabel("x [mm]", fontsize=8)
    ax.set_ylabel("z [mm]", fontsize=8)

    # Cross section of the channel.
    ax = fig.add_subplot(gs[0, 2])
    for line in section(shape, (0, 60, 0), (0, 1, 0)):
        ax.plot(line[:, 0], line[:, 2], color="#1f4e79", lw=1.0)
    ax.plot([0], [0], "+", color="#888888")
    _dim(ax, (-m["width"] / 2, 3.0), (m["width"] / 2, 3.0), f"{m['width']:.1f}")
    _dim(ax, (13.5, m["mating_face_z"]), (13.5, -m["outer_radius"]), f"{m['outer_radius'] + m['mating_face_z']:.0f}",
         offset=(2.5, 0))
    ax.set_aspect("equal")
    ax.set_xlim(-14, 18)
    ax.set_ylim(-16, 6)
    ax.set_title(f"Channel section (y = 60)\nmating face {-m['mating_face_z']:.0f} mm below the axis", fontsize=9)
    ax.set_xlabel("x [mm]", fontsize=8)
    ax.set_ylabel("z [mm]", fontsize=8)

    # Isometric views.
    for k, (view, title) in enumerate((((-0.55, -0.6, 0.58), "Isometric, block side"),
                                       ((0.6, 0.45, -0.66), "Isometric, underside"))):
        ax = fig.add_subplot(gs[1, 1 + k])
        _shaded_view(ax, tris, view=view, up=(0, 0, 1))
        ax.set_axis_off()
        ax.set_title(title, fontsize=9)

    for a in fig.axes:
        a.tick_params(labelsize=7)
    fig.suptitle("Pen holder dimensions read from pen-holder.step (CAD model, mm)", fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--step", type=Path, default=STEP_FILE)
    parser.add_argument("--figure", type=Path, help="write the figure with the views to this PNG file")
    args = parser.parse_args()
    shape = load_shape(args.step)
    m = measure(args.step)
    print(report(m))
    if args.figure:
        make_figure(args.figure, m, shape)
        print(f"wrote {args.figure}")
    return m


if __name__ == "__main__":
    main()
