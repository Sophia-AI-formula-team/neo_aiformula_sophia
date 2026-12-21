#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source ./base.sh
export PYTHONPATH="$PWD:$PYTHONPATH"
if [[ -f SHA256SUMS ]];then sha256sum --quiet -c SHA256SUMS;fi
sha256sum --quiet -c MODELS.sha256
colcon build --merge-install --base-paths src --executor sequential
source install/local_setup.bash
python3 -B tools/import_check.py
python3 -B tools/preflight.py
python3 -B tools/test_gap.py
python3 -B tools/test_segment_time.py
if [[ -f SHA256SUMS ]];then sha256sum SHA256SUMS | cut -d ' ' -f1 >install/.field-version;fi
