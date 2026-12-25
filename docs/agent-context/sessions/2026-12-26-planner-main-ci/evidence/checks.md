# Offline evidence, 2026-12-26 JST

In a fresh worktree, from the repository root with PowerShell, use the integration workflow source roots for PYTHONPATH. Only the Unix checkpoint module is omitted on Windows. No CI selection changes.

```powershell
$d='workspace/src/aiformula'
$sem="$d/perception/semantic_planning_system";$paths=Get-ChildItem -Directory "$d/control",$sem | Where-Object { $_.Name -notlike '*_bkup' } | ForEach-Object { $_.FullName
foreach($sub in 'tests','test'){if(Test-Path "$($_.FullName)/$sub"){"$($_.FullName)/$sub"}} }
$env:PYTHONPATH=$paths -join ';';python -B -m pytest -q -p no:cacheprovider --tb=short --ignore="$sem/semantic_local_planner_ros/tests/test_topo_checkpoint.py" --import-mode=importlib "$d/control/motor_controller/tests/test_gate.py" "$d/control/semantic_vehicle_wiring/tests" "$d/control/semantic_drive_bridge/tests" "$d/control/lane_mapping_lya_reference/test/test_neo_contract.py" "$d/perception/road_detector/test/test_output_contract.py" "$sem/semantic_planner_core/tests" "$sem/semantic_local_planner_ros/tests" "$d/launchers/test/test_mapassist_light_release.py"
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
python -B -m pytest -p no:cacheprovider -q --tb=short workspace/src/aiformula/control/lane_mapping_fixed_gnss/test
wsl.exe -d AFM-Jammy --exec env PYTHONPATH=workspace/src/aiformula/perception/semantic_planning_system/semantic_planner_core python3 -B -m unittest discover -s workspace/src/aiformula/perception/semantic_planning_system/semantic_local_planner_ros/tests -p test_topo_checkpoint.py
```

- Initial signal fixture used an obsolete odometry keyword. Seven failures, then 13 traffic and race tests passed after matching the current odometry API. With geometry and profile coverage the focused suite passed 35 tests.
- First broad run failed one validator caller because of an incompatible method signature. Restored the original signature and added a branch-protection regression. Final Windows integration and launcher tests passed 448, exit 0.
- First GNSS collection missed trajectory_follower. After correcting PYTHONPATH, instrumented baseline and candidate each passed 958 tests. Observed a 3.68 ms generation-one collection in a baseline frame 16. This supports investigating test isolation but does not prove the hosted timeout cause. The candidate also passed 958 tests without instrumentation, exit 0. No clock replacement, test retries on rejection or runtime changes.
- Linux checkpoint tests passed six locally. Two import errors remained after adding the core source root because the existing WSL environment lacks NumPy, exit 1. Run all eight on hosted Linux.
