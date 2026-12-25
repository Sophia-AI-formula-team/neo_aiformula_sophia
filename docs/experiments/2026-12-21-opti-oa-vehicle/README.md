# Optimization OA vehicle handoff

This is the 2026-12-21 vehicle experiment stacked on PR #58 at
`c61e0d1cefbf6298c5aee34a07c1713680612808`. The field build uses the OpenCV frontend and `opti_oa`.
The original `optimization_oa` package remains available alongside it.

## Configuration and connections

- Use the ordinary `allnodes.launch.py` with its default motor command topic. An existing terminal
  shortcut that selects `mapassist_allnodes.launch.py` or overrides `motor_cmd_topic` for MapAssist
  needs to be pointed at the ordinary launch for this experiment.
- The vehicle camera remains at its existing output settings. The field OA profile analyzes
  640 px wide images at ROI 0.5. The image and semantic-observation subscriptions each keep one
  queued message. CameraInfo and odometry retain their original queues.
- The OA launch shares the camera, CameraInfo, TF, odometry and CAN infrastructure already provided
  by `allnodes`. It starts the OpenCV semantic node, band planner and, when enabled, the UDP Joy
  handoff. The native `allnodes` lock identifies the owner of the existing mapping node.
- The UDP handoff uses the vehicle's installed DS4 bridge under `~/.local/share/af-pad`. That
  bridge and its configured sender are deployment dependencies. OA waits for authenticated,
  continuously neutral input and stable zero motor output before taking over the raw Joy topic.
  The stock mapper and motor controller continue to handle manual priority and input timeout.
- Use the adapter in the LYA launch to consume `/front_demo/opti_oa/status`. It derives the
  reference pose and omega from one checked `full_band` or `limited_band` and calls the original
  `lya_follower_connected_omegat_global` controller. The source default is 2.0 m/s. The adapter
  keeps the 0.50 s plan age limit and its odometry and command watchdogs.
- The monitor displays its own LYA output feed and the native arbitration status separately.
  Manual joystick commands on the shared motor command topic are excluded from the LYA trace.

| Message | ROS topic |
| --- | --- |
| ZED color image | `/aiformula_sensing/zed_node/left_image/undistorted` |
| ZED CameraInfo | `/aiformula_sensing/zed_node/left/camera_info` |
| Odometry | `/aiformula_sensing/gyro_odometry_publisher/odom` |
| Semantic observation | `/front_demo/semantic/observation` |
| Band and centerline status | `/front_demo/opti_oa/status` |
| Raw and mapped Joy | `/aiformula_control/joy_node/joy` and `/aiformula_control/joy_node/joy_l2_throttle` |
| Native motor command | `/aiformula_control/game_pad/cmd_vel` |
| LYA monitor feed | `/optimization_oa/lya_cmd_vel` |
| Native motor arbitration | `/aiformula_control/motor_controller/gate_status` |

## Entry points

The two ROS packages to build into the vehicle OA overlay are `optimization_oa` and
`aiformula_frontend_demo`. Build the updated `launchers` package in the native vehicle workspace
if the deployed `allnodes` does not already have the owner lock. The field defaults expect the
native setup at `/home/workspace/install/setup.bash` and ROS 2 Foxy.

Copy the five top-level runtime files from [tools/vehicle](../../../workspace/src/aiformula/perception/aiformula_frontend_demo/tools/vehicle)
into the OA workspace root alongside its `install/`. Start the ordinary native launch and then
start OA from a separate shell. The commands below assume the workspace is `~/optimization_oa_ws`.

```sh
source /home/workspace/install/setup.bash
ros2 launch launchers allnodes.launch.py
```

```sh
~/optimization_oa_ws/launch-standalone oa
```

`udp_joy:=false` is available for planner-only tests. The vehicle releases the UDP listener when
OA exits. A separate Concept or MapAssist session can already own the same camera, CAN, or UDP port.

For an isolated LYA output check, start `~/optimization_oa_ws/launch-standalone lya` with its default
`drive:=false`. The explicit `drive:=true` mode connects the same controller to the existing native
motor topic. Do not run the unadapted `ros2 run trajectory_follower lya_follower_connected_omegat_global`
for this path. It listens for legacy filtered points and cannot consume the OA status by itself.

On the monitoring computer, run the Python viewer with NumPy, OpenCV and Paramiko installed. Pass
a known vehicle SSH host and use keys or `OA_VIEWER_SSH_PASSWORD` from the local environment.
The host key must already be trusted on the monitoring computer.

```sh
python realtime_viewer.py --host VEHICLE_HOST --out FIELD_RUN_DIRECTORY
```

Run that command from the tool's `monitor` directory. Use `--vehicle-workspace` to select a
different remote overlay root and `--domain` for a matching ROS domain. The viewer binds
`127.0.0.1:8765` and receives the stream over SSH. Run telemetry is written on the monitoring
computer. Video is stored when the operator starts recording.

## Field results and remaining issues

See [evidence.json](evidence.json) for the aggregate measurements. This snapshot preserves code and
observed outcomes for review. Readable failures and comparisons are included below.

| Check | Result |
| --- | --- |
| Ordinary allnodes plus OA | Camera, planner, UDP neutral handshake, native Joy remap, arbitration and CAN Sender verified. |
| LYA connection | The adapted launch produced 58 nonzero outputs in the recorded trial. The native arbiter passed commands and the odometry reported motion. |
| Validity and freshness | Over a 22.75 s gap the planner produced 68 valid bands. The vehicle-side monitor saw 1 under 500 ms, and the LYA stream contained 67 zeros. Median received plan age increased from 491 to 540 ms. |
| Latency budget at 640 px | The initial cutover sample had 9/106 below 500 ms after warm-up, median 551 ms and P95 784 ms. That sample consisted of blocked starts. The matched median from capture stamp to semantic publication was 532 ms. |
| 320 px comparison | A stationary candidate run had 254/254 below 500 ms after warm-up. Same-frame comparisons showed weaker thin white-line extraction and missed distant cone candidates in four live frames. The 640 px profile was restored. |
| Starting on painted pavement | A pose facing green paint yielded `start_footprint_blocked`. Sampling the start width found 17–19 of 19 points in the green mask. In a separate scene, fragmented road support caused `insufficient_visible_band` before the minimum lookahead. |
| Angular limit | The original console logs values before clipping. One raw value was 5.153 rad/s. The monitored output respected ±0.4 rad/s, with eight samples at the limit. |
| Full lap and red-light behavior | A complete uninterrupted real-car lap and repeatable first-lap red-light stop were not established in this experiment. |

The 22.75 s driving window has end-to-end timestamps but no per-stage trace. Follow-up profiling
on the same 640 px setup showed significant time in road support, hole recovery and markings.
The evidence does not assign the entire historical latency increase to a specific function.
The next measurement should log one capture stamp across callback entry, semantic publication,
planner publication and the LYA age/odometry rejection reason. Keep the deadline explicit while
investigating the perception latency at native resolution.

The local field archive retains the source snapshot, full telemetry, console logs and comparison
images. This report contains aggregate evidence and excludes host addresses, personal paths, raw
imagery and raw odometry trajectories. The test's OA, LYA, UDP and ordinary allnodes processes were
closed after the run and its outputs were exported on the monitoring computer.
