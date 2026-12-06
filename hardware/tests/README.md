# Tests of the hardware scripts (simulation only)

Added in December 2026. These tests run `calib_ned.py` and `desenho_caneta.py` in their `--sim` mode, with the fake robot of each script, so no arm is needed. They are software checks of the script logic only and were not run on the robot: the fake robot has an approximate geometry, so the numbers it produces say nothing about the real Ned 1.

What is checked:

- `calib_ned.py --sim --yes --only C0,C1,C2,C3,C4,C5` ends with exit code 0, every module reports ok, and the CSV and JSON files of each module are written.
- `calib_ned.py` stops when a fault is injected with `--sim-fault temp` (over temperature) or `--sim-fault error` (hardware error without manual acceptance).
- `desenho_caneta.py --sim` draws every figure, writes `medicoes.csv` and gives the same measurements when run twice with the same seed.
- `desenho_caneta.py` stops when an over temperature fault is injected.
- `tools/plot_run.py` (`test_plot_run.py`) plots a `--sim` run of each script, and the mean and maximum XY error it computes for each figure match the ones printed by `desenho_caneta.py`.
- `kinematics/ned_fk.py` (`test_ned_fk.py`) gives the pose of the closed form at the PyNiryo home pose, at the home of the scripts and at other poses in the vertical plane, and the same chain code with the Ned2 URDF matches the forward kinematics values published in the PyNiryo test suite. This checks the computation only, not the robot.
- `kinematics/workspace.py` (`test_workspace.py`) puts the pen tip where asked when its joint solutions are rebuilt with the six joint chain of `ned_fk.py`, rejects points out of reach, gives the reachable radii and areas quoted in the main README and, when the OCP package is installed, reads the holder dimensions from the STEP file. Computation only, not checked on the robot.
- `tools/suture_path.py` (`test_suture_path.py`) places the stitch points like the linear pattern of the team package, keeps the needle arc on its circle and under the surface, orders the segments of the running suture and, with the six joint chain of `ned_fk.py`, checks that the joint angles put the tip on the path without an elbow flip. Concept in simulation only, not run on the robot.
- `cad/pen_holder_dimensions.py` (`test_pen_holder_dimensions.py`) reads the pen holder STEP file and gives the dimensions listed in `cad/pen-holder-dimensions.md`, with the volume checked against a mesh of the solid. It needs the OCP package (`pip install cadquery-ocp`) and is skipped without it, so it does not run in the GitHub Actions workflow. Dimensions of the CAD model only, not of the printed part.

To run them:

```
pip install numpy matplotlib pytest
pytest hardware/tests
```

The GitHub Actions workflow in `.github/workflows/tests.yml` runs the same tests on every push. It only needs Python, numpy and matplotlib; the ROS 2 package in `src/` is not part of this workflow.
