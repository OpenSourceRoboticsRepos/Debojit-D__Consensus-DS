---
venue: ICRA
year: 2026
repo: Debojit-D__Consensus-DS
url: https://github.com/Debojit-D/Consensus-DS
commit: d2ae7aa
paper: Consensus Driven Dynamical Systems Control for Dual-Arm Handover
languages: Python
ros: none (hardware scripts use ROS 1, stubbed in the replication)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/handover_sim.py
base_image: ubuntu:24.04
gpu_required: "no"
data: synthetic (poses from the repo's D1/D2 handover scripts; paper logs not published)
demo: upstream unit tests + kinematic simulation of the D1/D2 transfer phase driving the unmodified ACSF_humanoidv2 controller, coupled vs no-coupling ablation under slow/push/hold disturbances and obstacles
run_command: docker build -t osrr/debojit-d__consensus-ds:demo . && docker run --rm --cpus=3 -v $PWD/out:/out osrr/debojit-d__consensus-ds:demo
result: partial
result_detail: "unittest 15 OK, 1 skipped; sim 24/24 runs converge, coupled arrival mismatch < ablation in 12/12 (mean 0.94 s vs 4.20 s), obstacle clearance > 0 in all modulated runs; paper's hardware experiments and numbers not reproducible (no simulator, no logs)"
fixes: bit-exact test fixtures need Ubuntu 24.04 apt numpy 1.26.4 and NPY_DISABLE_CPU_FEATURES=AVX512* on AVX-512 CPUs; git installed so the git-history test skips cleanly; wrote a kinematic robot stand-in (ROS/PyKDL/DLSVelocityCommander stubs) since no simulator is provided
image_size: 596 MB
build_minutes: 4
work_minutes: 30
date: "2026-12-07"
---

## Summary

The repository holds a NumPy-only package (`consensus_ds`) for the consensus-clock
coupled position/orientation dynamical systems and spherical obstacle modulation,
plus the ROS 1 scripts that ran it on the authors' dual-arm humanoid (two Addverb
Heal arms). There is no simulator, and the paper's experiment logs aren't
published (the test manifest references `logs/final_plots/...` from a private
base commit `a468006`, which GitHub refuses to serve). The replication:

1. runs the upstream bit-exact regression tests in Docker: 15 OK, 1 skipped
   (the skipped test needs the private git history);
2. runs a headless kinematic simulation, `docker/handover_sim.py`, that drives the
   **unmodified** `DualDSSyncController._run_ds_move` from
   `scripts/hardware_combined/ACSF_humanoidv2.py`. ROS and PyKDL are stubbed, and
   `DLSVelocityCommander` is replaced by an ideal Cartesian robot with the same
   twist clipping (0.10 m/s, 0.25 rad/s), 100 Hz rate and termination logic
   (3 mm / 0.005 rad, sync mode waits for the partner). The simulation compares
   coupling (tau=1) with the no-coupling ablation (tau=0) on the D1 box and D2
   bottle transfer poses under disturbances and obstacles.

The qualitative claims hold in simulation. The consensus coupling cuts the
arrival-time mismatch sharply when one arm is slowed, pushed back or blocked, and
the modulation keeps the end effector outside the spheres. The paper reports
hardware results only; neither its numbers nor its logs are available, so the
result is `partial`.

## Repository

- `src/consensus_ds/synchronization.py`: `CoupledDSSynchronizer` (Eqs. 10-12, 22),
  `CoupledDSOrientationSynchronizer` (Eqs. 13-17, 23) and `build_consensus_clock`
  (Eq. 18).
- `src/consensus_ds/obstacle_modulation.py`: `DSModulatorSphereBased` (Eqs. 20-21)
  and `DSModulatorEllipsoidBased` (not used in the paper).
- `scripts/hardware_combined/`: ROS 1 controller (`ACSF_humanoidv2.py`), DLS IK
  (`combined_dls_ik.py`), grippers, and the handover scripts
  `10CA-ACSFHF_IntelDemo.py` (D1) and `10CA-ACSFHF_BottleDemo.py` (D2). Both are
  checked in as the tau=0 ablation.
- `tests/`: replays of fixed sequences compared bit-for-bit against outputs
  recorded from the original code, plus import checks with ROS stubbed.
- The project page (debojit.in/consensus-handover) and the README report no
  quantitative results.

## Steps

1. Read the README, `docs/PAPER_TO_CODE.md`, the package, the controller and the
   DLS commander. There is no simulator (MuJoCo, PyBullet or other). The
   experiments ran on hardware through ROS 1.
2. First image: `python:3.12-slim` with pip `numpy==1.26.4`, as stated in the
   README. The tests failed with `failures=5, errors=1`. The 5 failures are
   last-ulp differences, for example `...373121` against `...373122`, and the
   error is `FileNotFoundError: 'git'`.
   - `OPENBLAS_CORETYPE` variations had no effect.
   - `NPY_DISABLE_CPU_FEATURES=AVX512...` fixed the 3 DS-trace tests. The host
     i7-11700KF has AVX-512, and NumPy dispatches SVML `tanh` on it.
   - The 2 sphere/ellipsoid tests still differed in `M_s @ f` (gemv with the
     wheel's bundled OpenBLAS).
3. Switched to `ubuntu:24.04` with apt `python3` 3.12.3, `python3-numpy` 1.26.4
   (system OpenBLAS) and `git`. This is the environment the README names. With
   the AVX-512 dispatch disabled the result is `Ran 16 tests ... OK (skipped=1)`.
   Without the flag, the 3 DS-trace tests still fail. `run_demo.sh` exports the
   flag.
4. Wrote `docker/handover_sim.py`:
   - It stubs `rospy`, `geometry_msgs.msg`, `PyKDL` and `combined_dls_ik`, and
     swaps `threading` in `ACSF_humanoidv2` for a lock-step stepper (B then A,
     then both poses integrated, dt = 0.01 s). It then calls `_run_ds_move` with
     transfer-phase poses:
     - **D1**: B starts at the `asyncB` pick pose. The handover goals come from
       `10CA-ACSFHF_IntelDemo.py`. A's home is not in the repository, so A
       starts from the README example.
     - **D2**: B starts at `asyncB`, with goals from `10CA-ACSFHF_BottleDemo.py`.
       A starts at its retreat pose `asyncA2`, used as home.
   - Scenarios:
     - `nominal`.
     - `slow`: arm A executes 40 % of its command.
     - `push`: A is pushed 6 cm back toward its start at t = 1.5 s and held for 1 s.
     - `hold`: B is blocked for t in [1, 3] s.
     - `obstacle`: the paper's spheres. D1 uses obstacleA with r = 0.08; D2 uses
       obstacleB with r = 0.065, at the centres in the scripts.
     - `onpath` (synthetic): a 5 cm sphere 1 cm off the middle of A's straight path.
   - Each scenario runs with tau = 1 and tau = 0.
   - PASS criteria:
     - all coupled runs converge;
     - coupled mismatch is below the ablation in a majority of cases;
     - obstacle clearance stays positive.
5. Runtime is about 21 s wall for the whole container (tests and 24 + 16
   simulation runs) with `--cpus=3`. Host load average was 8.3 (`uptime` at
   00:46). Build took about 4 min, mostly apt.

## Result

```
Ran 16 tests in 0.351s
OK (skipped=1)          # skipped: 'Original Git history unavailable; recorded fixture still checked'
demo       scenario  tau  tB[s]  tA[s] |tA-tB|  maxdα meandα peB[mm] peA[mm] clear[mm] ok
D1_box     nominal     1   9.14   9.25    0.11  0.096  0.020    1.06    0.89         - Y
D1_box     nominal     0   6.76   7.60    0.84  0.154  0.051    0.00    0.00         - Y
D1_box     slow        1  20.40  21.40    1.00  0.279  0.062    0.75    0.80         - Y
D1_box     slow        0   6.76  19.02   12.26  0.509  0.140    0.00    0.00         - Y
D1_box     push        1  10.12  10.23    0.11  0.296  0.060    1.06    0.89         - Y
D1_box     push        0   6.76   8.61    1.85  0.296  0.105    0.00    0.00         - Y
D1_box     hold        1  10.40  10.51    0.11  0.346  0.098    1.06    0.89         - Y
D1_box     hold        0   8.77   7.60    1.17  0.568  0.226    0.00    0.00         - Y
D1_box     obstacle    1   9.16   9.27    0.11  0.090  0.019    1.06    0.90    A:56.0 Y
D1_box     obstacle    0   6.76   7.60    0.84  0.145  0.048    0.00    0.00    A:61.8 Y
D1_box     onpath      1  10.51  10.62    0.11  0.062  0.015    1.07    0.91     A:0.5 Y
D1_box     onpath      0   6.76   7.67    0.91  0.094  0.032    0.00    0.00     A:2.9 Y
D2_bottle  nominal     1   6.95   8.28    1.33  0.244  0.063    0.66    1.17         - Y
D2_bottle  nominal     0   2.75   6.66    3.91  0.419  0.154    2.93    0.00         - Y
D2_bottle  slow        1  16.01  19.05    3.04  0.390  0.113    0.46    1.05         - Y
D2_bottle  slow        0   2.75  16.66   13.91  0.752  0.267    2.93    0.00         - Y
D2_bottle  push        1   8.00   9.33    1.33  0.413  0.130    0.65    1.17         - Y
D2_bottle  push        0   2.75   7.67    4.92  0.767  0.294    2.93    0.00         - Y
D2_bottle  hold        1   6.99   8.32    1.33  0.251  0.055    0.65    1.16         - Y
D2_bottle  hold        0   4.76   6.66    1.90  0.261  0.080    2.93    0.00         - Y
D2_bottle  obstacle    1   6.97   8.30    1.33  0.235  0.060    0.66    1.17    B:25.3 Y
D2_bottle  obstacle    0   2.81   6.66    3.85  0.409  0.148    3.00    0.00    B:25.3 Y
D2_bottle  onpath      1   7.81   9.15    1.34  0.244  0.061    0.65    1.19     A:1.8 Y
D2_bottle  onpath      0   2.75   6.81    4.06  0.444  0.169    2.93    0.00     A:3.3 Y
[sim] coupled runs converged: 12/12; ablation runs converged: 12/12
[sim] coupled arrival mismatch smaller than ablation in 12/12 cases
[sim] mean arrival mismatch: coupled 0.94 s, no coupling 4.20 s
[sim] D1_box onpath arm A: min obstacle clearance 0.5 mm
[sim] D2_bottle onpath arm A: min obstacle clearance 1.8 mm
[sim] RESULT: PASS
[demo] RESULT: PASS
```

What the outputs show:

- **`progress.png`** shows position progress over time for both arms. With
  coupling, the faster arm slows down and waits on the shared clock. In the `slow`
  case, for example, D1 arm B goes from arriving 12.3 s before A to 1.0 s before.
- **`obstacle_paths.png`** plots clearance against time. Without modulation the
  `onpath` path cuts about 40 mm into the sphere. With modulation it stays
  outside, with a minimum clearance of 0.5 to 3.3 mm.
- **Cost of coupling.** Coupling makes the faster arm wait, so total motion time
  is longer: D1 nominal takes 9.2 s with coupling against 7.6 s without.
- **D2 residual mismatch.** About 1.3 s remains in D2. The slower arm A's
  rotation dominates, and convergence uses tight 3 mm / 0.005 rad thresholds, so
  the arms do not arrive at exactly the same moment.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Debojit-D__Consensus-DS.git
cd Debojit-D__Consensus-DS
docker build --progress=plain -t osrr/debojit-d__consensus-ds:demo .
mkdir -p out
docker run --rm --cpus=3 --name osrr_consensus_ds -v "$PWD/out:/out" osrr/debojit-d__consensus-ds:demo
# -> out/progress.png, out/obstacle_paths.png, out/results.json, out/<demo>_<scenario>_tau<0|1>.csv
# tests only:
docker run --rm --cpus=3 osrr/debojit-d__consensus-ds:demo bash -c \
  'NPY_DISABLE_CPU_FEATURES=AVX512F,AVX512CD,AVX512_SKX,AVX512_CLX,AVX512_CNL,AVX512_ICL python3 -m unittest discover -s tests -v'
```

## Limitations / notes

- **No paper numbers to compare.** The paper's experiments are hardware only (ROS
  1, Addverb Heal arms, Inspire hand). No simulator, no logs and no quantitative
  numbers are public, and the project page reports none. Simulation figures can
  therefore only be compared qualitatively.
- **Ideal robot model.** The simulation models a perfect Cartesian robot: no
  joint limits, no DLS damping effects, no tracking lag. The disturbances
  (`slow`, `push`, `hold`) and the synthetic `onpath` obstacle are my own
  choices; the paper does not specify them.
- **Start poses for arm A.** Neither A start pose is in the repository: the README
  example is used for D1 and the retreat pose for D2.
- **Faithful quirks.** The simulation keeps two quirks of the hardware
  controller: both arm callbacks step the shared clocks, so clocks advance twice
  per control period, and the clocks start at cross-arm progress.
- **Bit-exact tests and AVX-512.** The regression tests compare floats bit-exact.
  On AVX-512 CPUs they need `NPY_DISABLE_CPU_FEATURES` (exported by
  `run_demo.sh`) and the Ubuntu 24.04 apt NumPy. A pip NumPy wheel still fails 2
  sphere tests by 1 ulp. These are numerical-environment differences, not code
  bugs.
- **CPU only.** CPU-only and headless; no GPU is used or needed.
