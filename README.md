# SUTURA: Low-Cost Autonomous Suturing (hardware side)

![Pen holder for the Niryo Ned gripper](images/pen-holder.png)

SUTURA (Suture Robotisée Autonome à faible coût) is the year project of a team of three students in the Autonomous Robotics program at ENSTA (2026 to 2027, in progress). The goal is a demonstrator that goes from detecting an incision on a silicone suture pad to closing it, with a budget of about 2,000 euros. Tests are only done on silicone pads.

I am responsible for the hardware: the workstation of the Niryo Ned 1 arm and the integration of the arm with the rest of the system. This repository holds that part of the work. The ROS 2 software of the project is developed in the team repository.

## Contents

| File | What it does |
|---|---|
| `scripts/calib_ned.py` | Calibration suite for the Ned 1 from the PC (PyNiryo 1.0.5): pre-checks, motor calibration, joint offset, gain and backlash, settling time, Cartesian repeatability over a grid of the workspace and wrist stability. Writes CSV, JSON and a text summary for each run. Modules C0 to C5 are implemented. |
| `scripts/desenho_caneta.py` | Drawing test with a pen in the holder on flat paper: 5-point plane calibration, then squares, rectangles, triangles, circles and zigzags that imitate a running suture. |
| `scripts/teste_juntas.py` | Moves each joint alone from the home pose and measures the error after 0.5 s. |
| `scripts/teste_precisao.py` | Compares `move_pose` and `move_linear_pose` with two tool pitches on the same 8 cm square. |
| `scripts/teste_zigzag.py` | First zigzag suture test with the pen held by the gripper. |
| `cad/pen-holder.step` | Pen holder for the gripper (43 × 115 × 24 mm). |

`calib_ned.py` and `desenho_caneta.py` have a `--sim` mode with a fake robot, to check the whole flow without the arm:

```
python calib_ned.py --sim --yes --only C0,C1,C2,C3,C4,C5
python desenho_caneta.py --sim
```

The scripts need Python 3 and, on the real arm, `pyniryo` 1.0.5. Comments and console messages are in Portuguese.

## Team

Felipe Martins (hardware), Henrique Yuiti Kado and Thiago José Grangeiro Costa.

## Attribution and usage

Shared for portfolio and educational purposes. No license is granted for reuse or redistribution. For other uses, contact me through [LinkedIn](https://www.linkedin.com/in/felipe-m-k-m-martins).

## Author

Felipe Martins, Mechatronics Engineering student at UTFPR, double degree at ENSTA.
