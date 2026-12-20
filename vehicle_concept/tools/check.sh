#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
sha256sum --quiet -c SHA256SUMS
sha256sum --quiet -c MODELS.sha256
test "$(cat install/.field-version)" = "$(sha256sum SHA256SUMS | cut -d' ' -f1)"
source ./base.sh
source install/local_setup.bash
export PYTHONPATH="$PWD:$PYTHONPATH" CONCEPT_VISION=D19R
python3 -B tools/import_check.py
if [[ "$1" == --software ]];then python3 -B tools/preflight.py;else python3 -B tools/preflight.py --before-launch;fi
python3 -B tools/test_gap.py
python3 -B tools/test_segment_time.py
python3 -B - <<'PY'
import numpy as np, torch, time
from YOLOP_D.concept25 import FastPredictor
net=FastPredictor(device='cuda')
pic=np.full((360,640,3),128,np.uint8)
times=[]
for i in range(35):
    start=time.monotonic()
    net.predict(pic)
    torch.cuda.synchronize()
    times.append(1000*(time.monotonic()-start))
print("D19R synthetic input CUDA ms p50/p95 (30 frames)",np.percentile(times[5:],[50,95]))
PY
