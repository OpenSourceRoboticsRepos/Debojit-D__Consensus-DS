# Hardware integration

The ROS 1 controller and handover scripts we ran on our dual-arm humanoid:
two 6-DoF Addverb Heal arms on a common `Torso`. Robot B (right arm) has an
Inspire RH56 hand and robot A (left arm) has a parallel-jaw gripper.

This code is tied to our robot (topics, frames, paths and grippers), so use it
as a reference for your own integration. **The scripts move the real robot.**
Read through them before running anything.

## Files

| File | What it does |
|---|---|
| `ACSF_humanoidv2.py` | `DualDSSyncController`: sets up the DS for a move, runs one DLS thread per arm, applies obstacle modulation and can log every step to CSV |
| `combined_dls_ik.py` | `DLSVelocityCommander`: DLS joint-velocity control from the URDF/KDL chain at 100 Hz |
| `bi_manual_gripper_actions.py` | Parallel-jaw gripper (grasp/release actions) |
| `inspire_hand_gripper.py` | Inspire hand over serial, with grasp presets |
| `dual_home.py` | Sends both arms back to their home joint positions |
| `coordinated_sync_dsv2.py`, `collision_avoidance_ds.py` | Old import paths; they load [`src/consensus_ds`](../../src/consensus_ds/) so nothing needs installing |

To use the controller from your own script, add this directory to `sys.path`
(running a script from here does that for you):

```python
from ACSF_humanoidv2 import DualDSSyncController
```

## Handover scripts

Each script runs the same three phases:

1. **Pick** (no coupling). Both grippers open, robot B moves to the object
   while robot A stays where it is, and the hand grasps.
2. **Transfer.** Both arms move to the handover pose with the script's
   coupling gates. Robot A's gripper closes and the hand opens.
3. **Retreat** (no coupling). Both arms move away and robot A's gripper opens.

Both arms then go back home.

| Script | Object | Transfer gates (pos / ori) | Obstacle radii (B / A) | CSV log | Hand grasp / release |
|---|---|---|---|---|---|
| `10CA-ACSFHF_IntelDemo.py` | Box (D1 in the paper) | 0 / 0 (ablation) | 0 / 0 | yes | `grab_box` / `open_fully` |
| `10CA-ACSFHF_BottleDemo.py` | Bottle (D2 in the paper) | 0 / 0 (ablation) | 0 / 0 | yes | `grab_bottle` / `open_fully2` |
| `7CA-ACSFv2.py` | Box, earlier version | 1 / 1 | 0 / 0 | no | `grab_box` / `open_fully` |
| `7CA-ACSFv2_box.py` | Box, earlier version (incomplete) | 1 / 1 | 0 / 0 | no | `grab_box` / `open_fully` |

### Hardware Configuration Notes

- **Transfer coupling:** 10CA scripts currently use the no-coupling ablation
  settings. Coupled and obstacle-run settings are listed below.
- **Logging:** 10CA scripts write each move's CSV to the hard-coded `LOG_DIR`
  in `ACSF_humanoidv2.py`. An unavailable or unwritable directory stops execution
  before the first grasp. Importing these scripts also creates `./logs`.
- **Box script:** `7CA-ACSFv2_box.py` references undefined `error_data_phases`,
  causing a `NameError` after the first grasp; the sequence is incomplete.
- **Pose configuration:** 7CA poses predate the final robot mounts and require
  review against the current setup.

### Settings for the paper runs

Our logged runs used these settings in the transfer phase. The logs aren't
included here.

| Run | `tau_ci_pos` / `tau_ci_ori` | Obstacle radius |
|---|---|---|
| With obstacle | 1.0 / 1.0 | D1: `obstacleA_radius = 0.08`, D2: `obstacleB_radius = 0.065` |
| Without obstacle | 1.0 / 1.0 | 0 |
| Ablation (as checked in) | 0.0 / 0.0 | 0 |

The obstacle centers are already set in the scripts.

## Setup

None of the following is included in this repository:

| You need | Used by |
|---|---|
| ROS 1 with `rospy`, `geometry_msgs`, `sensor_msgs`, `std_msgs`, `actionlib` | Everything |
| PyKDL, `urdf_parser_py`, `kdl_parser_py`, NumPy, SciPy | `combined_dls_ik.py`, `ACSF_humanoidv2.py` |
| Matplotlib | The four scripts |
| pyserial | `inspire_hand_gripper.py` |
| Addverb `addverb_cobot_msgs` and the gripper action servers | `bi_manual_gripper_actions.py` |
| `trajectory_planners` from Addverb's Heal motion-planning workspace | `dual_home.py` (the scripts won't import without it) |
| Robot drivers publishing the topics below | Everything |

ROS interface (`ACSF_humanoidv2.py:415-444`, `dual_home.py:52-54`,
`bi_manual_gripper_actions.py:56-82`):

| | Robot B | Robot A |
|---|---|---|
| EE pose (`PoseStamped`) | `/robotB/end_effector_pose` | `/robotA/end_effector_pose` |
| Joint states | `/robotB/joint_states` | `/robotA/joint_states` |
| Joint velocity command | `/robotB/velocity_controller/command` | `/robotA/velocity_controller/command` |
| URDF parameter | `/robotB/robot_description` | `/robotA/robot_description` |
| KDL chain | `Torso` → `end_effector_right` | `Torso` → `end_effector_left` |
| Joints | `Joint_1` … `Joint_6` | `Joint_1` … `Joint_6` |
| Gripper | Inspire hand on `/dev/ttyUSB0`, 115200 baud | `/robotA/grasp_action`, `/robotA/release_action` |

### Values you'll likely need to change

| Where | What |
|---|---|
| `ACSF_humanoidv2.py:22` | `LOG_DIR`, an absolute path on our lab PC |
| `dual_home.py:10` | Absolute path to our `trajectory_planners` checkout |
| `bi_manual_gripper_actions.py:9` | Path to our Addverb catkin workspace (`~/Debojit_WS/...`) |
| `inspire_hand_gripper.py:10` | Serial port `/dev/ttyUSB0` |
| `dual_home.py:14-17` | Home joint positions |
| `ACSF_humanoidv2.py:189-198` | DS gains |
| `ACSF_humanoidv2.py:427-428, 442-443` | Velocity limits, 0.10 m/s and 0.25 rad/s |
| `ACSF_humanoidv2.py:115` | Distance over which angular velocity fades near an obstacle (`d_safe=0.05`) |
| `combined_dls_ik.py:79-86` | DLS damping, 100 Hz loop, convergence thresholds |
| The scripts | All start, handover and retreat poses, in our robot's `Torso` frame |

Not used by the scripts: `FrankaGripperSimpleController` in
`bi_manual_gripper_actions.py` (its imports are commented out) and the
`coordinated_sync_mode` path in `combined_dls_ik.py`.

## Running

With ROS, the Addverb workspaces and both robot drivers up, run a script from
the repository root:

```bash
python3 scripts/hardware_combined/10CA-ACSFHF_IntelDemo.py
```
