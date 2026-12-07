# Hardware scripts and tools

Guide to every file in `hardware/`, written in December 2026. It describes how to run each script and tool and what it reads and writes. It does not add any result: the tests on the arm are the ones described in the main [README](../README.md), and everything listed below under tools, kinematics and CAD is computation or simulation only and was not checked on the robot.

All commands are run from the repository root.

## Folder map

| Folder | Contents | Needs the arm |
|---|---|---|
| [`scripts/`](scripts/) | Calibration and test scripts for the Niryo Ned 1, run from the PC with PyNiryo 1.0.5. Comments and console messages are in Portuguese. | Yes, except `calib_ned.py` and `desenho_caneta.py` in `--sim` mode |
| [`tools/`](tools/) | Plots of the output of a run, and a running suture path concept | No |
| [`kinematics/`](kinematics/) | Forward kinematics of the Ned from the official Niryo URDF and reachable area of the pen tip | No |
| [`cad/`](cad/) | Pen holder for the gripper (STEP) and its dimensions read from the model | No |
| [`tests/`](tests/) | Tests of all the above, without the arm (see [`tests/README.md`](tests/README.md)) | No |

## Setup

```
pip install numpy matplotlib pytest      # every script in --sim mode, the tools and the tests
pip install pyniryo==1.0.5               # only to run the scripts on the arm
pip install cadquery-ocp                 # only to read the STEP file (cad/ and workspace.py --from-step)
```

The scripts in `scripts/` were written for the Ned 1 with software 3.1.1 and PyNiryo 1.0.5, connected to the PC by Ethernet. The address of the arm is a constant at the top of each script, and `calib_ned.py` and `desenho_caneta.py` also take it with `--ip`.

## Scripts for the arm (`scripts/`)

### `calib_ned.py`: calibration suite

Runs a sequence of calibration modules from the PC, without the pen. Each module asks before it moves (Enter runs it, `p` skips it, `q` leaves the suite), unless `--yes` or `--auto` is given.

| Module | What it does |
|---|---|
| C0 | Pre-checks: hardware status, tool, latency and pose |
| C1 | Motor calibration |
| Z0 | Moves the six joints to 0 rad, for a clean start |
| C2 | Joint offset, gain, backlash and spread |
| C3 | Settling time after a move |
| C4 | Cartesian repeatability and backlash on a grid of the workspace |
| C5 | Wrist stability, from the data of C4 |
| C6 to C10 | Listed in the menu as planned (pen TCP, surface plane, accuracy on paper, thermal drift, report); not implemented |

| Option | Effect |
|---|---|
| `--sim` | Fake robot, no hardware: runs the whole flow on the PC |
| `--yes` | Answers yes to every question |
| `--auto` | Skips the menu: checklist, one Enter, then the full sequence C0, C1, Z0, C2, C3, C4, C5 |
| `--only C0,C2` | Runs the listed modules in order, without the menu |
| `--fast` | Short version (fewer repetitions, 3 x 3 grid) to test the flow; not for calibrating |
| `--sim-fault temp`, `error` or `calib` | Injects a fault in `--sim` mode to test the safety checks: over temperature, hardware error, or motors not calibrated |
| `--seed N` | Seed of the fake robot |
| `--ip ADDRESS` | Address of the arm |
| `--out FOLDER` | Output folder (default `calib_runs`) |

Output: one folder per run, `calib_runs/<date_time>/` (with `_sim` at the end for `--sim` runs), with a CSV per module (`C2.csv`, `C3.csv`, `C4.csv`), a `summary_Cx.json` per module, `run_summary.json`, `console.log` and `resumo_run.txt` (summary, configuration and full console). C5 reads the C4 data of the last run when the current run has none.

Stopping: PyNiryo 1.0.5 has no function to stop a move in progress. Ctrl+C, or `p` or Esc between two moves (on Windows), ends the script, which lifts the arm to the safe height once the current move has finished. To stop immediately, use the physical button or the power supply.

```
python hardware/scripts/calib_ned.py --sim --yes --only C0,C1,C2,C3,C4,C5   # whole flow on the fake robot
python hardware/scripts/calib_ned.py --sim --yes --only C0 --sim-fault temp # stops on the over temperature check
python hardware/scripts/calib_ned.py                                         # on the arm, with the menu
```

### `desenho_caneta.py`: drawing test with the pen

Drawing test with the pen in the holder, on flat paper. The script calibrates the paper plane from 5 touch points and then draws the figures chosen in its menu: square, rectangle, triangle, circle, zigzag with and without the incision line, and a measurement pattern. The gripper is never opened, closed or changed: the script blocks any gripper call before it reaches the arm. Units on screen and in the configuration are mm and rad.

| Option | Effect |
|---|---|
| `--sim` | Fake robot with an automatic operator: runs the whole flow on the PC |
| `--sim-manual` | Fake robot, with the operator typing the keys (to practise) |
| `--sim-fault temp`, `calib`, `traj1` or `traj2` | Injects a fault in `--sim` mode: over temperature, motors not calibrated, failure of the pose moves, or failure of both move functions |
| `--seed N` | Seed of the fake robot |
| `--ip ADDRESS` | Address of the arm |
| `--out FOLDER` | Output folder (default `draw_runs`) |

Output: `draw_runs/<date_time>/` (with `_sim` for `--sim` runs), with `medicoes.csv` (plane touches, commanded and read pose of every vertex, measurements), `console.log` and `resumo_run.txt`. Stopping works as in `calib_ned.py`.

```
python hardware/scripts/desenho_caneta.py --sim --out out    # whole flow on the fake robot
python hardware/scripts/desenho_caneta.py                    # on the arm
```

### Earlier test scripts

These three scripts have no options and no `--sim` mode: they import PyNiryo and connect to the arm when they start. Speed, positions and number of repetitions are constants at the top of each file.

| Script | What it does | Before running |
|---|---|---|
| `teste_juntas.py` | Moves each joint alone from the home pose (0, 0.5, -1.25, 0, 0, 0) rad, reads the joints after 0.5 s and prints the error, three times per target | Free area, no pen in the gripper |
| `teste_precisao.py` | Runs the same 8 cm square with `move_pose` and `move_linear_pose`, each with pitch 1.57 and 1.50 rad, and prints the error and the fraction of the path covered at every corner | Free arm, nothing on the table within reach |
| `teste_zigzag.py` | First running suture test with the pen held by the gripper: incision line and zigzag, with height adjustment at both ends of the incision, in contact or in the air | Cardboard box fixed to the table as the surface |

```
python hardware/scripts/teste_juntas.py
```

## Tools (simulation and computation only)

### `tools/plot_run.py`: plots of a run

Reads the output folder of a `calib_ned.py` or `desenho_caneta.py` run and draws one figure. For the drawing test: the commanded figures with the pose read at each vertex, and the XY error of every vertex by figure. For the calibration: the joint error of C2, the settling curves of C3 and the mean error on each cell of the C4 grid. It only reads the CSV and JSON files, so it works the same on a `--sim` run and on a run from the arm. It also prints the error table of the run.

```
python hardware/tools/plot_run.py out/<run folder> --out drawing.png
python hardware/tools/plot_run.py calib_runs/<run 1> calib_runs/<run 2>   # one figure per folder, saved as plot_run.png inside it
```

### `kinematics/ned_fk.py`: forward kinematics

Pose of `tool_link` (the frame that PyNiryo returns with `get_pose`) for six joint angles, with the link offsets and joint limits of the official Niryo URDF (sources in the main README). Nominal model: no joint offsets, no pen holder.

```
python hardware/kinematics/ned_fk.py                          # PyNiryo home pose
python hardware/kinematics/ned_fk.py 0 0.5 -1.25 0 0 0        # any six joint angles [rad]
python hardware/kinematics/ned_fk.py --figure fk.png          # figure of three poses
```

### `kinematics/workspace.py`: reachable area of the pen tip

Reachable radius and area of the pen tip on horizontal planes, with the pen orientation of `desenho_caneta.py` and a 220 mm tool (85 mm gripper, 115 mm holder, 20 mm of pen out of the holder), and whether the drawing area of `desenho_caneta.py` is inside. Collisions with the table are not checked.

| Option | Effect |
|---|---|
| `--pen-out MM` | Pen length out of the holder (default 20 mm, assumed) |
| `--pitch RAD` | Tool pitch (default 1.50 rad, as in `desenho_caneta.py`) |
| `--heights MM [MM ...]` | Heights of the planes in the table and the figure |
| `--figure FILE` | Writes the figure |
| `--from-step` | Reads the holder length from the STEP file (needs cadquery-ocp) |

```
python hardware/kinematics/workspace.py
python hardware/kinematics/workspace.py --pen-out 30 --pitch 1.5708 --heights 0 50
```

### `tools/suture_path.py`: running suture path, concept

Builds the path of a running suture over a straight incision (stitch points, needle arc under the surface, crossing over the top to the next stitch) and solves the joint angles of every waypoint with the closed form of `workspace.py`. It does not send anything to the arm. It exits with code 2 when a waypoint is out of reach.

| Option | Effect |
|---|---|
| `--center X Y` | Middle of the incision in the base frame (default 240, 0 mm) |
| `--length MM` | Incision length along y (default 60 mm) |
| `--surface-z MM` | Height of the surface (default 50 mm, an example value) |
| `--depth MM` | Depth of the needle pass (default 3 mm) |
| `--pen` | Straight pass at the pen press depth of `desenho_caneta.py`, to draw the same path on paper later |
| `--csv FILE` | Writes every waypoint with its segment, stitch, tip position, orientation and joint angles |
| `--figure FILE` | Writes the figure |

```
python hardware/tools/suture_path.py --csv path.csv --figure suture-path.png
python hardware/tools/suture_path.py --length 40 --depth 4 --surface-z 60
```

### `cad/pen_holder_dimensions.py`: dimensions from the STEP model

Reads [`cad/pen-holder.step`](cad/pen-holder.step) with OCP and prints the dimensions of the pen holder (pen channel, mating face, clamping block, screw holes, volume), the values written in [`cad/pen-holder-dimensions.md`](cad/pen-holder-dimensions.md). These are dimensions of the CAD model, not of the printed part. Needs cadquery-ocp.

```
python hardware/cad/pen_holder_dimensions.py
python hardware/cad/pen_holder_dimensions.py --figure pen-holder-views.png
```

## Typical use without the arm

```
python hardware/scripts/desenho_caneta.py --sim --out out
python hardware/tools/plot_run.py out/<run folder> --out drawing.png
pytest hardware/tests
```

The fake robots of the two scripts have an approximate geometry and a simplified error model, so the numbers of a `--sim` run only show that the flow and the files are right; they say nothing about the accuracy of the real Ned 1.
