# SUTURA: Low-Cost Autonomous Suturing

<p align="center">
  <img src="images/ned-workstation.jpg" alt="Niryo Ned 1 arm with its gripper" width="420">
</p>

SUTURA (Suture Robotisée Autonome à faible coût) is the year project of a team of three students in the Autonomous Robotics program at ENSTA (2026 to 2027, in progress). The goal is a demonstrator that goes from detecting an incision on a silicone suture pad to closing it, with a budget of about 2,000 euros. Tests are only done on silicone pads.

The planned pipeline: a sensor captures the wound area, the system builds a 2.5D map of the surface, computes the stitch points, turns them into arm trajectories and joint commands, and asks the user to confirm each critical step.

I am responsible for the hardware: the workstation of the Niryo Ned 1 arm and its integration with the rest of the system.

## Repository contents

```
src/sutura/        ROS 2 package of the team (ament_python, ROS 2 Jazzy)
ARCHITECTURE.md    architecture of the package: what is implemented and what is planned
docs/SETUP.md      environment setup (ROS 2 Jazzy, PyNiryo 1.0.5, network with the Ned 1)
hardware/README.md guide to the scripts and tools of hardware/
hardware/scripts/  my calibration and test scripts for the Ned 1 (Python, PyNiryo 1.0.5)
hardware/tools/    tools that read the output of the scripts (plots) and a running suture path concept (simulation only)
hardware/kinematics/  forward kinematics of the Ned from the official Niryo URDF and reachable area of the pen tip
hardware/tests/    tests of the scripts in --sim mode
hardware/cad/      pen holder for the gripper (STEP) and its dimensions read from the model
images/            photos and figures used in this README
media/             video of a drawing test on the arm (no sound)
```

## ROS 2 package (team)

Current state, as described in [`ARCHITECTURE.md`](ARCHITECTURE.md):

- **Implemented:** data models (point, orientation, pose, stitch target, 2D grid map), a linear suture pattern generator, an arm driver interface with a mock driver and a driver for the MAKIINA arm, RViz markers and unit tests.
- **In the team repository, not included here:** a ROS 2 driver for the Niryo Ned 1, which replaced the MAKIINA as the project arm. `ARCHITECTURE.md` was written before this driver and still lists it as planned.
- **Planned:** vision, trajectory planning, control and supervisor nodes.

The unit tests need ROS 2 (`geometry_msgs`, `rclpy`). The documentation is in Portuguese and the code in English.

## Hardware work (mine)

| File | What it does |
|---|---|
| `hardware/scripts/calib_ned.py` | Calibration suite for the Ned 1 from the PC: pre-checks, motor calibration, joint offset, gain and backlash, settling time, Cartesian repeatability over a grid of the workspace and wrist stability. Writes CSV, JSON and a text summary for each run. Modules C0 to C5 are implemented. |
| `hardware/scripts/desenho_caneta.py` | Drawing test with a pen in the holder on flat paper: 5-point plane calibration, then squares, rectangles, triangles, circles and zigzags that imitate a running suture. |
| `hardware/scripts/teste_juntas.py` | Moves each joint alone from the home pose and measures the error after 0.5 s. |
| `hardware/scripts/teste_precisao.py` | Compares `move_pose` and `move_linear_pose` with two tool pitches on the same 8 cm square. |
| `hardware/scripts/teste_zigzag.py` | First zigzag suture test with the pen held by the gripper. |
| `hardware/cad/pen-holder.step` | Pen holder for the gripper (43 × 115 × 24 mm). It is an intermediate step: drawing with a pen tests the arm trajectories before any suturing tool is used. |

`calib_ned.py` and `desenho_caneta.py` have a `--sim` mode with a fake robot, to check the whole flow without the arm:

```
python hardware/scripts/calib_ned.py --sim --yes --only C0,C1,C2,C3,C4,C5
python hardware/scripts/desenho_caneta.py --sim
```

On the real arm they need `pyniryo` 1.0.5. Comments and console messages of these scripts are in Portuguese.

A guide to every script and tool of `hardware/`, with their options and output files, is in [`hardware/README.md`](hardware/README.md) (December 2026).

### Plots of a run (December 2026)

[`hardware/tools/plot_run.py`](hardware/tools/plot_run.py) reads the output folder of a `calib_ned.py` or `desenho_caneta.py` run and plots it: for the drawing test, the commanded figures with the pose read at each vertex and the XY error per vertex; for the calibration, the joint error of C2, the settling curves of C3 and the mean error on each cell of the C4 grid. It only reads the CSV files, so it works the same on a run from the arm.

```
python hardware/scripts/desenho_caneta.py --sim --out out
python hardware/tools/plot_run.py out/<run folder> --out drawing.png
```

The two figures below come from `--sim` runs, with the fake robot of each script. They are simulation only and were not made on the robot: the fake robot has an approximate geometry and a simplified error model, so the numbers show how the tool works and say nothing about the accuracy of the real Ned 1.

![Plot of a desenho_caneta.py run in --sim mode](images/sim-run-drawing.png)

![Plot of a calib_ned.py run in --sim mode](images/sim-run-calibration.png)

### Forward kinematics of the Ned (December 2026)

[`hardware/kinematics/ned_fk.py`](hardware/kinematics/ned_fk.py) computes the pose of `tool_link` (the frame that PyNiryo returns with `get_pose`) from the six joint angles of the Ned 1. The link offsets, joint axes and joint limits are copied from the URDF of the Ned in the official Niryo ROS stack, [`niryo_robot_description/urdf/ned`](https://github.com/NiryoRobotics/ned_ros/blob/a9f54963b81f4ac094335b3f96b0e4fa727b8b74/niryo_robot_description/urdf/ned/without_mesh_niryo_ned.urdf.xacro) (with the hand to tool distance and the limits from [`niryo_ned_param.urdf.xacro`](https://github.com/NiryoRobotics/ned_ros/blob/a9f54963b81f4ac094335b3f96b0e4fa727b8b74/niryo_robot_description/urdf/ned/niryo_ned_param.urdf.xacro)). It is a computation tool only and was not checked on the robot: it gives the nominal pose of the Niryo model, without the joint offsets and gains that `calib_ned.py` measures, and without the pen holder.

```
python hardware/kinematics/ned_fk.py                    # PyNiryo home pose
python hardware/kinematics/ned_fk.py 0 0.5 -1.25 0 0 0  # any six joint angles [rad]
```

| Joints [rad] | tool_link position [mm] | Pitch [rad] |
|---|---|---|
| All at 0 | (288.2, 0, 434.2) | 0 |
| PyNiryo home, (0, 0.3, -1.3, 0, 0, 0) | (130.5, 0, 176.3) | 1.00 |
| Home of `calib_ned.py` and `teste_juntas.py`, (0, 0.5, -1.25, 0, 0, 0) | (135.1, 0, 213.5) | 0.75 |

The PyNiryo home pose is the one of `move_to_home_pose` in [PyNiryo 1.0.5](https://github.com/NiryoRobotics/pyniryo/blob/v1.0.5/pyniryo/api/tcp_client.py), "a position where the forearm lays on shoulder". The tests in [`hardware/tests/test_ned_fk.py`](hardware/tests/test_ned_fk.py) compare both home poses, and other poses in the vertical plane of the arm, with a closed form written from the same link lengths, and check that joint 1 turns the arm about the vertical axis and joint 6 only rolls the tool. The same chain code, run with the Ned2 URDF of the same repository, gives the two forward kinematics results published by Niryo in the [PyNiryo test suite](https://github.com/NiryoRobotics/pyniryo/blob/a6f02c0bc440bdb156e1320778e70647854d3869/tests/02_move_functions.py) within their 1 cm rounding, which checks the way the URDF transforms are chained.

![Forward kinematics of the Ned in three poses](images/ned-fk-home.png)

### Reachable area with the pen holder (December 2026)

[`hardware/kinematics/workspace.py`](hardware/kinematics/workspace.py) computes where the pen tip can reach on a horizontal plane, with the pen orientation of `desenho_caneta.py` (roll 0, pitch 1.50 rad, yaw pointing away from the base). It is a geometry tool only and was not checked on the robot. It uses the link lengths of the URDF above, the tighter of the URDF joint limits and the limit table of `desenho_caneta.py`, and a tool length of 220 mm from `tool_link` to the pen tip:

| Part | Length | Source |
|---|---|---|
| Gripper | 85 mm | TCP of the Standard gripper (ID 11) in the `tool_list` parameter of the [Niryo tools commander documentation](https://niryorobotics.github.io/ned_ros/packages/high_level/niryo_robot_tools_commander.html), used as the position of the finger ends where the holder halves are screwed (not measured on the gripper) |
| Pen holder | 115 mm | [`hardware/cad/pen-holder.step`](hardware/cad/pen-holder.step), read with OCP: 43.3 x 115 x 24 mm, pen channel of 9.35 mm radius centred between the two M3 holes, so the pen lies on the gripper axis |
| Pen out of the holder | 20 mm | assumed, not measured; option `--pen-out` |

For each point of a 1 mm grid of radius and height, the script places `tool_link` and joint 5 from the tip and the pitch, solves joints 2 and 3 in closed form (both elbow solutions) and keeps the point when joints 2, 3 and 5 are inside the limits. Joint 1 then sweeps it within its limits (plus or minus 2.80 rad). Collisions of the arm, the gripper or the pen with the table are not checked.

| Height of the pen tip | Reachable radius | Area of the plane | Drawing area of `desenho_caneta.py` inside |
|---|---|---|---|
| 0 mm (bottom of the base) | 128 to 477 mm | 5912 cm² | yes |
| 50 mm | 145 to 464 mm | 5440 cm² | yes |
| 100 mm | 151 to 445 mm | 4906 cm² | yes |

The drawing area of the script (x from 180 to 300 mm, y from -90 to 90 mm) is inside the reachable area for every tip height up to 225 mm. The outer radius at the bottom of the base needs the arm almost fully stretched, so the useful area for drawing is smaller than the table suggests. With the pen pointing straight down (`--pitch 1.5708`) the radii shrink by about 20 mm, and every 20 mm of pen out of the holder lowers the highest plane that still contains the whole drawing area by about 20 mm.

```
python hardware/kinematics/workspace.py --figure images/ned-workspace-pen.png
python hardware/kinematics/workspace.py --pen-out 30 --pitch 1.5708
python hardware/kinematics/workspace.py --from-step     # rereads the holder from the STEP (needs cadquery-ocp)
```

![Reachable pen tip positions of the Ned with the pen holder](images/ned-workspace-pen.png)

The tests in [`hardware/tests/test_workspace.py`](hardware/tests/test_workspace.py) rebuild reachable points with the six joint chain of `ned_fk.py` at random joint 1 angles and check the tip position and orientation, check unreachable points, the values of the table and, when OCP is installed, the dimensions read from the STEP file.

### Pen holder dimensions (December 2026)

[`hardware/cad/pen-holder-dimensions.md`](hardware/cad/pen-holder-dimensions.md) lists the dimensions of the pen holder read from the STEP model with OCP by [`hardware/cad/pen_holder_dimensions.py`](hardware/cad/pen_holder_dimensions.py): pen channel, mating face, clamping block, screw holes, volume, and views and sections of the part. They are dimensions of the CAD model, not measurements of the printed holder.

![Views and sections of the pen holder from the STEP model](images/pen-holder-views.png)

### Running suture path, concept (December 2026)

[`hardware/tools/suture_path.py`](hardware/tools/suture_path.py) builds the path of a continuous (running) suture over a straight incision. It is a concept in simulation only: it computes a path and checks it against the kinematics above, it does not send anything to the arm, and it was not run on the robot.

- **Stitch points:** the same as the `LinearPatternGenerator` of the team package and the zigzag of `desenho_caneta.py`: incision along y, first stitch 3 mm from the start, one stitch every 5 mm, entry 4 mm on the +x side and exit 4 mm on the -x side.
- **Path of each stitch:** descent to the entry, needle pass from the entry to the exit on a circular arc under the incision (the path of the tip of a curved needle whose lowest point is `--depth` below the surface), lift at the exit, then travel over the top of the incision, diagonally, to the next entry, which is where the thread of a running suture crosses. Knots, thread tension and the tissue are not modelled. With `--pen` the pass is a straight line at the pen press depth of `desenho_caneta.py` (0.5 mm), so the same path could later be drawn on paper.
- **Kinematics:** pen orientation of `desenho_caneta.py` (roll 0, pitch 1.50 rad, yaw pointing away from the base) and the 220 mm tool of `workspace.py`. Each point is solved with the closed form of `workspace.py`, keeping the elbow solution closest to the previous point, and checked against the joint limits. The tool keeps the same orientation during the pass, so only the tip follows the arc: a real curved needle would also have to turn about the incision axis.

Default example: 60 mm incision centred at (240, 0) mm, the default figure size and centre of `desenho_caneta.py`, with the surface at z = 50 mm and a pass depth of 3 mm. Both values are examples, not measured on the pad; on the arm the surface height would come from the plane calibration of `desenho_caneta.py`.

| Result (default example) | Value |
|---|---|
| Stitches | 11 |
| Waypoints (one every 1 mm or less) | 412, all inside the joint limits |
| Needle arc | radius 4.17 mm, 10.7 mm of arc per stitch |
| Thread length | 117.7 mm under the surface, 94.3 mm over the top |
| Joint ranges | q1 -0.114 to 0.097 rad, q2 0.075 to 0.136, q3 -0.612 to -0.524, q5 -1.075 to -0.993 |
| Largest joint change between two waypoints | 0.005 rad (no elbow flip) |

![Running suture path: top view, needle pass of the first stitch and joint angles](images/suture-path.png)

```
python hardware/tools/suture_path.py --csv path.csv --figure images/suture-path.png
python hardware/tools/suture_path.py --length 40 --depth 4 --surface-z 60
python hardware/tools/suture_path.py --pen
```

The script exits with code 2 when a waypoint is out of reach. The CSV has, for every waypoint, the segment, the stitch number, the tip position, the orientation and the six joint angles. The tests in [`hardware/tests/test_suture_path.py`](hardware/tests/test_suture_path.py) check the stitch points, the geometry of the arc, the order of the segments, the pen version and, with the six joint chain of `ned_fk.py`, that the joint angles put the tip on the path.

### At the workstation

The Ned 1 of the project and the pen holder on its gripper, with drawing tests on the real arm.

| Pen holder on the gripper | Pen holder (CAD) |
|---|---|
| ![Pen holder clamped in the gripper](images/pen-holder-printed.jpg) | ![CAD model of the pen holder for the Niryo Ned gripper](images/pen-holder.png) |

| Circle drawn by the arm | Stitch pattern drawn along a line |
|---|---|
| ![Circle drawn with the pen holder](images/pen-test-circle.jpg) | ![Arm drawing a stitch pattern with the pen](images/pen-test-zigzag.gif) |

The video of the stitch pattern test (12 s, no sound) is in [`media/pen-test-zigzag.mp4`](media/pen-test-zigzag.mp4).

## Team

Felipe Martins (hardware), Henrique Yuiti Kado and Thiago José Grangeiro Costa.

## Attribution and usage

Shared for portfolio and educational purposes with the agreement of the team. The code is released under the MIT License (see [`LICENSE`](LICENSE)). For other uses, contact me through [LinkedIn](https://www.linkedin.com/in/felipe-m-k-m-martins).

## Author

Felipe Martins, Mechatronics Engineering student at UTFPR, double degree at ENSTA.
