#!/bin/bash
# Never starts nodes or opens CAN interfaces.
set -e
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
source "$HOME/openarm_ws/install/setup.bash"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
export MPLCONFIGDIR="$(mktemp -d)" ROS_HOME="$(mktemp -d)"
mkdir -p data figures evidence
sha256sum -c evidence/inputs.sha256
bash compile.sh
bin/codec > data/codec.txt
python3 common.py > evidence/start.txt
python3 mechanics.py > evidence/mechanics.txt
python3 extra_checks.py > evidence/extra.txt
python3 traces.py > evidence/traces.txt
python3 -m unittest -v test_diag
(cd .. && python3 -m unittest -v test_arm_checks test_motion_recorder)
echo "Offline analysis complete"
