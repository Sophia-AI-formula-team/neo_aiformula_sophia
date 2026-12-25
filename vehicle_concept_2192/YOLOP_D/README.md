# YOLOP_D19R | Concept offline candidate
Use the entire YOLOP_D folder in an isolated copy, not b1.pth alone.
Keep the original D package to roll back. No change to planner settings.
Use the existing Concept torch + torchvision environment. From the parent:
python -m YOLOP_D.infer --help
from YOLOP_D.concept25 import FastPredictor
runtime = FastPredictor(device='cuda')
_, ego, lane, detections = runtime.predict(frame)
Input: undistorted left BGR uint8, 640x360. IDs 1 person, 3 car, 10 light, 91 cone.
Single D forward. Same lane/area and localization, person scores suppressed only for checked empty-region matches. A large car proposal
can be relabelled as a cone without dropping its obstacle box. Validation selection and parent SHA256 in model.json.
Check obstacle recall and controller behavior offline before vehicle operation.

Smoke test: python -B -m YOLOP_D.infer --device cuda --mode fast
All three outputs use exactly one D encoder. No second RGB model or tracker.
Retain the unmodified parent as a rollback. This archive is not an Orin engine.

D19: use the same undistortion, thresholds and input as the parent.
FastPredictor returns BGR, ego mask, lane mask and raw detections.
For the adjacent class use graph.raw(bgr) instead of predict, never run both.
Its road class IDs are 0 background, 1 ego and 2 adjacent.
One checkpoint, one camera, no tracker in this package.
The archived regression suite is not a closed-loop vehicle test.
Run the provided smoke test and measure latency on the target before use.

Joint identity and position training. Original person score recovery enabled.
Ground position adjustment: False. This is a simulation candidate.

D19R: same weights as D19. A score promotion is cancelled only if it would
duplicate a stronger overlapping person. No existing strong person box is removed.
No controller or vehicle acceptance is included.
