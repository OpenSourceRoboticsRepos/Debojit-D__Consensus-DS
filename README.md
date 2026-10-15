# Consensus Driven Dynamical Systems Control for Dual-Arm Handover

Code for our IEEE ICRA 2026 paper by [Debojit Das](https://www.debojit.in/)<sup>1</sup>,
[Siddhi Jain](https://www.linkedin.com/in/siddhijain2109?originalSubdomain=in)<sup>2</sup>, [Rajesh Kumar](https://www.linkedin.com/in/rajesh-kumar-7a4329109/)<sup>2</sup>
and [Harish J. Palanthandalam-Madapusi](https://harish.people.iitgn.ac.in/)<sup>1</sup>.

<sup>1</sup> [IITGN Robotics Laboratory](https://research.iitgn.ac.in/robotics/), Indian Institute of Technology Gandhinagar<br>
<sup>2</sup> [Addverb Technologies Limited](https://addverb.ai/)

- **Paper:** 2026 IEEE International Conference on Robotics and Automation (ICRA),
  pp. 5829–5836. DOI: [10.1109/ICRA57385.2026.11696649](https://doi.org/10.1109/ICRA57385.2026.11696649)
- **Project website:** <https://debojit.in/consensus-handover/>
- **Supplementary video:** <https://www.youtube.com/watch?v=zxFjl94DrLo>

Each arm runs a first-order dynamical system (DS) for position and
orientation. A shared consensus clock, built from both arms' translational and
rotational progress, couples them, so the arms reach the handover pose at the
same time even when one of them is slowed down or pushed off course. Spherical
obstacle modulation bends the path around obstacles, and a damped
least-squares (DLS) controller turns the commanded twist into joint
velocities.

## Video

<a href="https://youtu.be/zxFjl94DrLo">
  <img src="https://img.youtube.com/vi/zxFjl94DrLo/maxresdefault.jpg" alt="Watch the consensus-driven dual-arm handover experiments" width="100%">
</a>

[Watch the supplementary video of the dual-arm handover experiments](https://youtu.be/zxFjl94DrLo)

## Two ways to use this repository

| You want to… | Use | Requirements |
|---|---|---|
| **1. Use the controller on your own robot** | The `consensus_ds` Python package in [`src/consensus_ds/`](src/consensus_ds/) | Python ≥ 3.8 and NumPy |
| **2. See how we ran it on our humanoid** | The ROS controller and handover scripts in [`scripts/hardware_combined/`](scripts/hardware_combined/) | ROS 1 and our robot setup; you'll need to adapt it (see the [hardware README](scripts/hardware_combined/README.md)) |

## Repository layout

```text
DS-Control/
├── src/consensus_ds/            # the DS controller as a Python package
│   ├── synchronization.py       #   position/orientation DS and consensus clock
│   └── obstacle_modulation.py   #   obstacle modulation
├── scripts/hardware_combined/   # ROS integration and handover scripts
│   ├── ACSF_humanoidv2.py       #   dual-arm controller (DualDSSyncController)
│   ├── combined_dls_ik.py       #   DLS joint-velocity controller
│   ├── bi_manual_gripper_actions.py, inspire_hand_gripper.py, dual_home.py
│   ├── coordinated_sync_dsv2.py, collision_avoidance_ds.py   # old import paths
│   └── 7CA-ACSFv2*.py, 10CA-ACSFHF_*Demo.py                  # handover scripts
├── docs/PAPER_TO_CODE.md        # where each equation lives in the code
└── tests/
```

## Using the `consensus_ds` package

```bash
python3 -m pip install .        # or: python3 -m pip install -e .
```

| Class / function | What it does (paper equations) |
|---|---|
| `CoupledDSSynchronizer` | Position DS: progress (10), clocks (11), velocity (12), coupling gate (22) |
| `CoupledDSOrientationSynchronizer` | Orientation DS: progress (16), clocks (17), angular velocity (15), coupling gate (23). Quaternions are `[x, y, z, w]` |
| `build_consensus_clock` | Shared consensus clock (18) |
| `DSModulatorSphereBased` | Spherical obstacle modulation (20)–(21) |
| `DSModulatorEllipsoidBased` | Ellipsoidal modulation; not used in our experiments |

One control step for two arms, in the same order our hardware controller uses:

```python
import numpy as np
from consensus_ds import (
    CoupledDSSynchronizer,
    CoupledDSOrientationSynchronizer,
    build_consensus_clock,
    DSModulatorSphereBased,
)

# Two arms: start/goal positions (m) and [x, y, z, w] quaternions.
x_start = [np.array([-0.30, -0.40, 0.10]), np.array([0.40, -0.30, 0.05])]
x_goal  = [np.array([ 0.02, -0.43, 0.19]), np.array([0.05, -0.41, 0.23])]
q_start = [np.array([0.98, 0.17, -0.02, 0.05]), np.array([0.01, 1.00, -0.05, 0.05])]
q_goal  = [np.array([0.75, -0.06, 0.66, 0.06]), np.array([0.04, -0.68, -0.07, 0.73])]

# Gains from our hardware runs; tau = 1 couples the arms, tau = 0 decouples them.
pos_ds = CoupledDSSynchronizer(x_start, x_goal, beta1=4.0, beta2=0.1, A_gain=5.0, tau_ci_pos=1.0)
ori_ds = CoupledDSOrientationSynchronizer(q_start, q_goal, beta1=0.2, beta2=0.5, A_gain=3.0, tau_ci_ori=1.0)
obstacle = DSModulatorSphereBased(np.array([0.2, -0.4, 0.15]), 0.05)

# One control step.
x_now, q_now = x_start, q_start
alpha_p = [pos_ds.compute_alpha(x, x1, x2) for x, x1, x2 in zip(x_now, x_start, x_goal)]
alpha_q = ori_ds._all_alpha_rot(q_now)
z_c = build_consensus_clock(alpha_p, alpha_q)       # shared clock, Eq. (18)
ori_ds._update_z_rot(alpha_q, z_c_global=z_c)       # orientation clocks, Eq. (17)
v = pos_ds.compute_velocity(x_now, z_c)             # position clocks + velocities
w = ori_ds.compute_angular_velocity(q_now)          # angular velocities
v0 = obstacle.compute(x_now[0], lambda _: v[0])     # obstacle modulation, Eq. (21)
```

A few things to know when integrating it:

- `compute_velocity` steps the position clocks itself. The orientation clocks
  are stepped separately with `_update_z_rot`. That method and
  `_all_alpha_rot` start with an underscore but are meant to be called.
- The clocks take one Euler step of size 1 per call, whatever your control
  rate is.
- The outputs are desired twists. Apply your own velocity limits and inverse
  kinematics.
- There are no frame conversions. Give all positions and quaternions in one
  frame.

## Hardware integration

[`scripts/hardware_combined/`](scripts/hardware_combined/) has the controller
we ran on two 6-DoF Addverb Heal arms mounted as a humanoid, with an Inspire
RH56 hand on the right arm and a parallel-jaw gripper on the left. It's
specific to that setup: ROS topics, frames, file paths, a serial port, vendor
message packages and an external homing module are all hard-coded, so treat it
as a reference rather than something to run as-is.

| Script | What it is |
|---|---|
| `10CA-ACSFHF_IntelDemo.py` | Box handover (D1 in the paper), currently set up as the no-coupling ablation |
| `10CA-ACSFHF_BottleDemo.py` | Bottle handover (D2 in the paper), currently set up as the no-coupling ablation |
| `7CA-ACSFv2.py` | Earlier box handover with coupling on |
| `7CA-ACSFv2_box.py` | Incomplete hardware reference; see the hardware configuration notes |

The [hardware README](scripts/hardware_combined/README.md) explains the
scripts, the settings for the paper's coupled and obstacle runs, and what you
need to set up.

## Implementation notes

- **Obstacles on the robot.** Besides the translational modulation of
  Eqs. (20)–(21), the hardware callbacks scale the angular velocity by
  `clip(d / d_safe, 0, 1)`, where `d` is the distance to the obstacle surface
  and `d_safe = 0.05` m. Section III-C leaves orientation unmodulated.

See [`docs/PAPER_TO_CODE.md`](docs/PAPER_TO_CODE.md) for where each equation
is implemented.

## Tests

```bash
python3 -m unittest discover -s tests -v
```

The tests run fixed input sequences through the package and compare the
results exactly against outputs recorded from our original code. They cover
coupled and decoupled motion, progress, clocks, quaternion edge cases and
obstacle modulation. They also check that the hardware scripts import (with
ROS stubbed out) and that both callbacks use the Eq. (18) clock. We ran them
with Python 3.12.3 and NumPy 1.26.4. They don't exercise ROS or the robot.

## License

MIT, see [`LICENSE`](LICENSE).

## Citation

```bibtex
@inproceedings{das2026consensus,
  title     = {Consensus Driven Dynamical Systems Control for Dual-Arm Handover},
  author    = {Das, Debojit and Jain, Siddhi and Kumar, Rajesh and
               Palanthandalam-Madapusi, Harish J.},
  booktitle = {2026 IEEE International Conference on Robotics and Automation (ICRA)},
  year      = {2026},
  pages     = {5829--5836},
  doi       = {10.1109/ICRA57385.2026.11696649}
}
```

The obstacle modulation builds on Khansari-Zadeh and Billard (Autonomous
Robots, 2012).
