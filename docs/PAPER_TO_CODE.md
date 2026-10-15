# Paper-to-code map

Where each part of *Consensus Driven Dynamical Systems Control for Dual-Arm
Handover* (ICRA 2026,
[10.1109/ICRA57385.2026.11696649](https://doi.org/10.1109/ICRA57385.2026.11696649))
lives in the code. Equation numbers follow the paper.

Files:

- **S**: [`src/consensus_ds/synchronization.py`](../src/consensus_ds/synchronization.py)
- **M**: [`src/consensus_ds/obstacle_modulation.py`](../src/consensus_ds/obstacle_modulation.py)
- **H**: [`scripts/hardware_combined/ACSF_humanoidv2.py`](../scripts/hardware_combined/ACSF_humanoidv2.py) (ROS controller)
- **D**: [`scripts/hardware_combined/combined_dls_ik.py`](../scripts/hardware_combined/combined_dls_ik.py) (DLS controller)

| Paper | Code | Notes |
|---|---|---|
| Eqs. (2)–(4): asynchronous position DS | S, `CoupledDSSynchronizer.compute_velocity` (`term2`) | What you get with `tau_ci_pos = 0` |
| Eqs. (5)–(7): asynchronous orientation DS | S, `CoupledDSOrientationSynchronizer.compute_angular_velocity` (`term2`) | What you get with `tau_ci_ori = 0` |
| Eq. (9): sliding position attractor | S, `compute_velocity` | Built into the velocity expression; not computed on its own |
| Eq. (10): translational progress | S, `compute_alpha` | Not clipped; returns 0 if start and goal coincide |
| Eq. (11): position clock | S, `update_z` | Euler step, `dt = 1` by default |
| Eq. (12): coupled position velocity | S, `compute_velocity` (`term1 + term2`) | `A_x` and `A_p` are the same gain, `A_gain * I` |
| Eq. (13): quaternion displacement | S, `compute_angular_velocity` (`Delta`) | |
| Eq. (14): sliding quaternion target | S, `compute_angular_velocity` | Built into the velocity expression; not computed on its own |
| Eq. (15): coupled angular velocity | S, `compute_angular_velocity` (`term1 + term2`) | `A_R` and `A_q` are the same gain |
| Eq. (16): rotational progress | S, `_alpha_rot`, `_all_alpha_rot` | Clipped to [0, 1] |
| Eq. (17): orientation clock | S, `_update_z_rot` | `lam = 0` gives Eq. (17); `lam > 0` mixes in each arm's own progress |
| Eq. (18): consensus clock | S, `build_consensus_clock`; H, `ds_callback_B` / `ds_callback_A` | The callbacks compute it inline with the same `2(N+1)` denominator |
| Eqs. (19)–(20): modulation matrix | M, `DSModulatorSphereBased.modulation_matrix` | Raises at the obstacle center |
| Eq. (21): modulated velocity | M, `DSModulatorSphereBased.compute`; H, both callbacks | |
| Eqs. (22)–(23): coupling gates | S, `tau_ci_pos`, `tau_ci_ori` | The scripts switch them between 0 and 1 per phase |
| Fig. 3: overall pipeline | H, `_run_ds_move`, `ds_callback_B`, `ds_callback_A` | One DLS thread per arm; both share the DS objects |
| Fig. 3: DLS velocity controller | D, `compute_dls_ik`, `run` | `J^T (J J^T + λ² I)^-1` at 100 Hz; the twist is first clipped to the velocity limits |
| Appendix A / B | S, `compute_velocity` / `compute_angular_velocity` | Derivations of Eqs. (12) and (15) |

## Notes

- Arm lists are ordered `[robotB, robotA]` on the robot. Positions are
  `(3,)` arrays; quaternions are `[x, y, z, w]`.
- Progress (`alpha`) is measured from the current pose. The clocks (`z`) are
  integrated separately and aren't clipped.
- On the robot, each arm's local clock starts at its progress measured along
  the line from the *other* arm's start to its own goal, so it isn't exactly 1.
- No frame conversions happen anywhere. Poses are used as the robot driver
  publishes them.
- Gains on the robot: position `beta1=4.0, beta2=0.1, A_gain=5.0`, orientation
  `beta1=0.2, beta2=0.5, A_gain=3.0`.
- `DSModulatorEllipsoidBased` isn't part of the paper. Its equation numbers
  refer to Khansari-Zadeh and Billard (Autonomous Robots, 2012), the paper's
  reference [17].
