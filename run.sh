#!/usr/bin/env bash
# One command: ./run.sh   (needs python3 3.9 to 3.12, and git; about 2-3 minutes on a laptop)
# Another interpreter: PYTHON=/path/to/python3.12 ./run.sh
set -euo pipefail
cd "$(dirname "$0")"
PY="${PYTHON:-python3}"
"$PY" -c 'import sys; sys.exit(0 if (3, 9) <= sys.version_info[:2] <= (3, 12) else "needs Python 3.9 to 3.12 (the pinned numpy 2.0.2)")'
MENAGERIE_COMMIT=98a70c569c4c1b6da467a20012f766ee1f8dc521
SHARPA_COMMIT=d2db0b8ba4aeb737e6274d4c4386e210eedfa1da
[ -d .venv ] || "$PY" -m venv .venv
.venv/bin/pip install -q mujoco==3.3.7 numpy==2.0.2
if [ ! -d inputs/menagerie/sharpa_wave ]; then
  rm -rf inputs/menagerie && mkdir -p inputs
  git clone -q --filter=blob:none --no-checkout https://github.com/google-deepmind/mujoco_menagerie inputs/menagerie
  git -C inputs/menagerie sparse-checkout set sharpa_wave
  git -C inputs/menagerie checkout -q "$MENAGERIE_COMMIT"
fi
if [ ! -d inputs/sharpa/wave_01/W01_firmware_joint_limits ]; then
  rm -rf inputs/sharpa && mkdir -p inputs
  git clone -q --filter=blob:none --no-checkout https://github.com/sharpa-robotics/sharpa-urdf-usd-xml inputs/sharpa
  git -C inputs/sharpa sparse-checkout set wave_01/W01_firmware_joint_limits
  git -C inputs/sharpa checkout -q "$SHARPA_COMMIT"
fi
mkdir -p out
.venv/bin/python sharpa_stop_measured.py "$PWD/inputs" "$PWD/out" | tee out/stdout.txt
# The four grasp targets against Sharpa's firmware soft limits and side-joint lookup tables (reads Sharpa's files as text).
.venv/bin/python check_firmware_limits.py "$PWD/inputs" "$PWD/inputs/sharpa/wave_01/W01_firmware_joint_limits" \
  out/stdout.txt | tee out/firmware_check.txt
# One line to paste back: does your printout match the sealed run's, row for row?
.venv/bin/python result_digest.py sharpa-stop-test out/stdout.txt sealed_20261125-1007/stdout.txt
