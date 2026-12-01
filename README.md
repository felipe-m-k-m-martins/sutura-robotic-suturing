# SUTURA: Low-Cost Autonomous Suturing

![Niryo Ned 1 arm with the pen holder in its gripper, after drawing a circle](images/cover.jpg)

SUTURA (Suture Robotisée Autonome à faible coût) is the year project of a team of three students in the Autonomous Robotics program at ENSTA (2026 to 2027, in progress). The goal is a demonstrator that goes from detecting an incision on a silicone suture pad to closing it, with a budget of about 2,000 euros. Tests are only done on silicone pads.

The planned pipeline: a sensor captures the wound area, the system builds a 2.5D map of the surface, computes the stitch points, turns them into arm trajectories and joint commands, and asks the user to confirm each critical step.

I am responsible for the hardware: the workstation of the Niryo Ned 1 arm and its integration with the rest of the system.

## Repository contents

```
src/sutura/        ROS 2 package of the team (ament_python, ROS 2 Jazzy)
ARCHITECTURE.md    architecture of the package: what is implemented and what is planned
docs/SETUP.md      environment setup (ROS 2 Jazzy, PyNiryo 1.0.5, network with the Ned 1)
hardware/scripts/  my calibration and test scripts for the Ned 1 (Python, PyNiryo 1.0.5)
hardware/cad/      pen holder for the gripper (STEP)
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

### At the workstation

The Ned 1 of the project and the pen holder on its gripper, with drawing tests on the real arm.

| Ned 1 arm | Pen holder on the gripper |
|---|---|
| ![Niryo Ned 1 arm at the workstation](images/ned-workstation.jpg) | ![Pen holder clamped in the gripper](images/pen-holder-printed.jpg) |

| Pen holder (CAD) | Stitch pattern drawn along a line |
|---|---|
| ![CAD model of the pen holder for the Niryo Ned gripper](images/pen-holder.png) | ![Arm drawing a stitch pattern with the pen](images/pen-test-zigzag.gif) |

The photo at the top shows a circle drawn by the arm with the pen holder.

The video of the stitch pattern test (12 s, no sound) is in [`media/pen-test-zigzag.mp4`](media/pen-test-zigzag.mp4).

## Team

Felipe Martins (hardware), Henrique Yuiti Kado and Thiago José Grangeiro Costa.

## Attribution and usage

Shared for portfolio and educational purposes with the agreement of the team. The code is released under the MIT License (see [`LICENSE`](LICENSE)). For other uses, contact me through [LinkedIn](https://www.linkedin.com/in/felipe-m-k-m-martins).

## Author

Felipe Martins, Mechatronics Engineering student at UTFPR, double degree at ENSTA.
