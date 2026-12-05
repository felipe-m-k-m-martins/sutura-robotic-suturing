# Pen holder dimensions (from the STEP model)

Added in December 2026. These dimensions are read from the CAD model [`pen-holder.step`](pen-holder.step) with OCP, the OpenCASCADE bindings of cadquery, by [`pen_holder_dimensions.py`](pen_holder_dimensions.py). They are the dimensions of the model, not measurements of the printed part, which was not measured for this document.

```
pip install numpy matplotlib cadquery-ocp
python hardware/cad/pen_holder_dimensions.py                                  # prints the dimensions
python hardware/cad/pen_holder_dimensions.py --figure images/pen-holder-views.png
```

The STEP file holds one solid: one half of the holder, with a flat mating face. Coordinates below are the ones of the STEP file, in mm: y along the pen, from the end of the clamping block (y = 0) to the free end of the channel (y = 115); z = 0 on the pen axis, with the part below it; x across, with the part symmetric about x = 0.

![Views and sections of the pen holder from the STEP model](../../images/pen-holder-views.png)

## Overall

| Dimension | Value |
|---|---|
| Length (y) | 115.00 mm |
| Width (x) | 22.50 mm (side faces at x = ±11.25 mm) |
| Height (z) | 21.33 mm, from z = -22.33 mm to the mating face at z = -1.00 mm |
| Volume | 17.22 cm³ |
| Surface area | 95.3 cm² |

The default bounding box of OCP (`BRepBndLib.Add`), which is not tight, gives 43.27 x 115.00 x 24.00 mm. `step_measurements()` in [`workspace.py`](../kinematics/workspace.py) uses that box, and the 43 x 115 x 24 mm quoted in the main README come from it. The width and height of the solid itself, from the tight box (`BRepBndLib.AddOptimal`) and from the side and bottom faces, are 22.50 mm and 21.33 mm. The length of 115 mm, the only value used by the reachable area computation, is the same with both boxes.

## Pen channel

| Feature | Value |
|---|---|
| Channel radius | 9.35 mm (diameter 18.70 mm), axis at x = 0, z = 0 |
| Channel length | 93.00 mm, from y = 22.00 to 115.00 mm |
| Mating face | plane z = -1.00 mm, 1.00 mm below the pen axis |
| Outer surface | radius 13.00 mm about the pen axis, cut by the side faces |
| Wall thickness at the bottom of the channel | 3.65 mm |
| Flat lips on the mating face, each side | 1.95 mm |

The mating face is 1 mm below the axis, so if the other half is a mirror copy of this one, the two mating faces stay 2 mm apart when both halves touch the same pen.

## Clamping block

| Feature | Value |
|---|---|
| Block length | 22.00 mm, from y = 0 to the start of the channel |
| Bottom face | z = -22.33 mm, flat from y = 0 to 16.56 mm |
| Lower step | top face at z = -9.83 mm from y = 0 to 6.00 mm |
| Fillet between the step and the upper part | radius 4.00 mm, ending on the face y = 10.00 mm |
| Upper part | from y = 10.00 to 22.00 mm, up to the mating face |
| Transition from the block to the channel | conical face from y = 15.00 to 22.00 mm, half angle 59.74°, tangent to the 13 mm outer radius at y = 22 mm |

## Screw holes

Two holes parallel to the pen axis, through the lower part of the block:

| Feature | Value |
|---|---|
| Hole centres | x = -7.25 and +7.25 mm (14.50 mm apart), z = -16.08 mm, halfway between the bottom face and the lower step |
| Small diameter | 2.90 mm, from y = 0 (end face of the block) to y = 3.00 mm |
| Large diameter | 5.50 mm, from y = 3.00 mm up to y = 20.9 mm, where it opens on the conical face |

The pen channel is centred between the two holes in x, so the pen lies on the line halfway between them.

## Checks

[`../tests/test_pen_holder_dimensions.py`](../tests/test_pen_holder_dimensions.py) reads the STEP file again and checks the values of this page, checks the volume against a mesh of the solid and checks that the tight width and height match the side and bottom faces. It is skipped when OCP is not installed, as in the GitHub Actions workflow, which only installs numpy, matplotlib and pytest.
