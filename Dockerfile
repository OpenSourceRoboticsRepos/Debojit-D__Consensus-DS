# Replication image for Consensus-DS (ICRA 2026, "Consensus Driven Dynamical
# Systems Control for Dual-Arm Handover"). CPU-only, headless, no ROS.
#
# Build:
#   docker build --progress=plain -t osrr/debojit-d__consensus-ds:demo .
# Run (unit tests + kinematic handover simulation; plots/CSV to ./out):
#   docker run --rm --cpus=3 --name osrr_consensus_ds -v "$PWD/out:/out" osrr/debojit-d__consensus-ds:demo
# Prints "[demo] RESULT: PASS|FAIL".
#
# The paper's experiments ran on a real dual-arm robot (ROS 1, Addverb Heal
# arms); docker/handover_sim.py replaces the robot/DLS layer by an ideal
# Cartesian kinematic model and drives the unmodified hardware controller
# (scripts/hardware_combined/ACSF_humanoidv2.py) with ROS/PyKDL stubbed.
#
# The upstream regression tests compare floats bit-for-bit with fixtures the
# authors recorded with Python 3.12.3 + NumPy 1.26.4, i.e. Ubuntu 24.04's
# python3/python3-numpy (system OpenBLAS). On AVX-512 CPUs NumPy dispatches
# AVX-512 (SVML) kernels that change the last ulp, so run_demo.sh disables them
# with NPY_DISABLE_CPU_FEATURES (a pip numpy wheel fails 2 tests even then).
FROM ubuntu:24.04
ENV DEBIAN_FRONTEND=noninteractive PYTHONDONTWRITEBYTECODE=1 \
    OMP_NUM_THREADS=3 OPENBLAS_NUM_THREADS=3 MKL_NUM_THREADS=3 MPLBACKEND=Agg
# git: lets test_live_original_versus_refactored run (it skips, the baseline commit is not public)
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3 python3-numpy python3-matplotlib python3-pip python3-setuptools git \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/consensus-ds
COPY . /opt/consensus-ds
RUN pip3 install --no-cache-dir --break-system-packages --no-deps --no-build-isolation . && rm -rf build src/*.egg-info
CMD ["bash", "docker/run_demo.sh"]
