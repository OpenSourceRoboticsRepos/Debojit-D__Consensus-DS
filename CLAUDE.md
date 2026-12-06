# CLAUDE.md

## What this is

Code for "Consensus Driven Dynamical Systems Control for Dual-Arm Handover"
(ICRA 2026, DOI 10.1109/ICRA57385.2026.11696649). Each arm runs a first-order
dynamical system (DS) for position and orientation; a shared consensus clock
(Eq. 18) built from both arms' translational and rotational progress couples
them so they reach the handover pose together. Spherical obstacle modulation
(Eqs. 20-21) bends the path; a DLS controller maps twists to joint velocities.

- `src/consensus_ds/` NumPy-only package: `CoupledDSSynchronizer` (position,
  Eqs. 10-12), `CoupledDSOrientationSynchronizer` (Eqs. 13-17),
  `build_consensus_clock` (Eq. 18), `DSModulatorSphereBased` (Eqs. 20-21).
- `scripts/hardware_combined/` ROS 1 code for the real robot (two Addverb Heal
  arms, Inspire hand, gripper): `ACSF_humanoidv2.DualDSSyncController`
  (`_run_ds_move`, `ds_callback_B/A`), `combined_dls_ik.DLSVelocityCommander`
  (100 Hz DLS, 0.10 m/s / 0.25 rad/s clipping, 3 mm / 0.005 rad convergence),
  handover scripts `10CA-ACSFHF_{Intel,Bottle}Demo.py` (D1 box, D2 bottle,
  checked in as the tau=0 ablation).
- `docs/PAPER_TO_CODE.md` equation-to-code map. `tests/` bit-exact regression
  tests against fixtures recorded from the original code, plus import checks
  with ROS stubbed.

No simulator is included; the paper's experiments are hardware only and their
logs are not published.

## Build / run (native)

```bash
python3 -m pip install .
python3 -m unittest discover -s tests -v
```

## Docker (replication)

- `Dockerfile` (ubuntu:24.04, apt python3 3.12.3 + numpy 1.26.4 = the authors'
  test environment, matplotlib). Default command `docker/run_demo.sh`:
  1. upstream unit tests (with `NPY_DISABLE_CPU_FEATURES=AVX512...`, needed
     on AVX-512 CPUs for the bit-exact fixtures),
  2. `docker/handover_sim.py`: kinematic simulation of the transfer phase of
     D1/D2. It imports the unmodified `ACSF_humanoidv2.py`, stubs
     rospy/geometry_msgs/PyKDL, replaces `DLSVelocityCommander` by an ideal
     Cartesian robot (same clipping and termination logic, 100 Hz, lock-step
     B then A) and runs coupled (tau=1) vs ablation (tau=0) under scenarios
     nominal / slow (A at 40 % speed) / push (A pushed 6 cm back, held 1 s) /
     hold (B blocked 2 s) / obstacle (paper's spheres) / onpath (synthetic
     sphere on A's path). Prints a table (arrival times, mismatch, progress
     mismatch, final errors, clearance) and `[sim] RESULT`, writes
     `progress.png`, `obstacle_paths.png`, `results.json`, per-run CSVs to /out.
  Ends with `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t osrr/debojit-d__consensus-ds:demo .
docker run --rm --cpus=3 --name osrr_consensus_ds -v "$PWD/out:/out" osrr/debojit-d__consensus-ds:demo
```

CPU only, headless, runs in well under a minute.
