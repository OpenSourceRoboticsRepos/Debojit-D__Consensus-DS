#!/usr/bin/env bash
# Headless demo: (1) upstream unit tests, (2) kinematic dual-arm handover
# simulation driving the unmodified ACSF_humanoidv2 controller.
# Prints "[demo] RESULT: PASS|FAIL". Outputs (plots, CSV, JSON) in ${DEMO_OUT:-/out}.
set -u
cd /opt/consensus-ds
OUT="${DEMO_OUT:-/out}"
# Bit-exact fixtures were recorded on a CPU without AVX-512: disable NumPy's AVX-512 kernels
export NPY_DISABLE_CPU_FEATURES="${NPY_DISABLE_CPU_FEATURES-AVX512F,AVX512CD,AVX512_SKX,AVX512_CLX,AVX512_CNL,AVX512_ICL}"
mkdir -p "$OUT"
echo "[demo] python $(python3 -c 'import sys;print(sys.version.split()[0])'), numpy $(python3 -c 'import numpy;print(numpy.__version__)')"
echo "[demo] === upstream tests: python3 -m unittest discover -s tests -v ==="
python3 -m unittest discover -s tests -v 2>&1 | tee "$OUT/unittest.log"
T=${PIPESTATUS[0]}
echo "[demo] === kinematic handover simulation ==="
python3 docker/handover_sim.py --out "$OUT"
S=$?
echo "[demo] unittest exit=$T, simulation exit=$S"
if [[ $T -eq 0 && $S -eq 0 ]]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
