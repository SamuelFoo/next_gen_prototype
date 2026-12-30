# Would a short wait have avoided a replan?

This [#94 experiment](https://github.com/open-rmf/next_gen_prototype/issues/94) scores the original route after each recorded executor blockage. Offline replay leaves planning and occupancy unchanged. The optional live mode below exercises the same decision with the path server and plan executor.

## Try a live wait in simulation

Build and source the demo as described below. Start the [optional vision node](#optional-local-vision-hint) for robot1 before launch to include local inference. Without that node, the tracker alone determines whether to wait.

```bash
export GZ_PARTITION=sim
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py \
  scenario:=simple motion_case:=crossing motion_wait:=true
```

By default the executor publishes reports directly. With `motion_wait:=true`, only robot1's executor reports go through `/robot1/motion/blocked`. The relay forwards them to `/robot1/plan/error` immediately unless a recent map, matching plan, progress and observed cells support a wait. An unknown track needs a fresh positive hint. The relay never waits for inference. It checks the original route on each map and cancels the pending report if the route clears or the plan changes. Otherwise it forwards the report after two seconds of wall time, even if map updates stop. A new obstruction after clearance can trigger another report on the same plan.

Watch `/robot1/motion/decision` alongside `/robot1/plan`. The relay publishes `/robot1/motion/projection` and `/robot1/motion/tracks` for inspection. The wait only affects replan requests. It sends no stop or drive commands. Keep this experiment in simulation and retain local obstacle avoidance. Use the default direct reporting mode for the offline comparison below so that its recording includes every executor report.

For controlled comparisons, run the relay separately with the executor remapping shown below. Use a separate ROS domain for each run. The default relay uses observed motion. Add `-p fixed_wait:=true` to try the same two-second budget on every matching map blockage. For immediate replanning, run the executor directly without the remap or relay.

```bash
ros2 run rmf_plan_executor rmf_plan_executor --ros-args \
  -r /robot1/plan/error:=/robot1/motion/blocked
# In another terminal
ros2 run rmf_layered_map_server_demo motion_wait --ros-args -r __ns:=/robot1
```

With labeled camera data, add `-p use_masks:=true` to the relay and publish aligned instance IDs on `/robot1/inner/camera/masks`. For a single tracked instance with ID 1, set the hint node's `target` parameter to a description such as `the walking person`. The default prompt asks for red objects. Do not use one target description to associate several people.

## Record one run

Build and source the [two-robot demo](../README.md#two-robot-obstacle-replanning-demo). Use the same ROS domain in all terminals. The simulator, camera bridge and obstacle commands share `GZ_PARTITION`, which defaults to `sim`.

Start recording before launch to capture static transforms and the initial plan. Use a fresh bag directory per run. The recorder uses simulation time so the wait and track ages follow the simulator even if rendering slows down.

```bash
ros2 bag record --use-sim-time -o crossing --topics \
  /clock /map /replan_scenario/markers \
  /robot1/plan /robot1/plan/progress /robot1/plan/error \
  /robot1/inner/tf /robot1/inner/tf_static /robot1/inner/scan \
  /robot1/inner/camera/image /robot1/inner/camera/info \
  /robot1/inner/motion_hint
```

Launch the demo in a second terminal.

```bash
export GZ_PARTITION=sim
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py \
  scenario:=simple motion_case:=crossing
```

Keep recording past the replacement plan and at least one map update beyond the wait budget. Stop the recorder with Ctrl-C. Repeat with a new bag per case.

| motion_case | What to check |
| --- | --- |
| off (default) | Original demo without the added camera |
| bar | Long static obstacle. Parts outside the camera view have no label |
| parcel | Red 0.5 m square box. Check for false motion as the robot turns |
| crossing | Pedestrian-sized box travels sideways at 0.6 m/s, pauses from 2 to 3 s, then resumes |
| door | Sliding panel moves for 1 s, stalls across the route for 3 s, then opens further |

Times start at spawn. The script uses Gazebo pose requests at 4 Hz. Scenario markers show the last acknowledged target, not independent measurements. The crossing box supplies matching visual and collision geometry. The door models a panel only. It has no controller state or permission signal. Use `scenario:=warehouse` to examine occlusion. Check the actual plan and visibility in each run. A narrow prop can miss a route or clear before the debounce. A run with no report contributes no policy samples.

## Replay and inspect

```bash
ros2 run rmf_layered_map_server_demo motion_replay crossing crossing_view \
  --wait 2 --robot robot1 > crossing.jsonl
rviz2 -d "$(ros2 pkg prefix --share rmf_layered_map_server_demo)/rviz/motion.rviz" \
  --ros-args -p use_sim_time:=true
# In another terminal
ros2 bag play crossing_view --clock
```

The derived bag contains only visualization topics under `/motion`. Green dots show projected returns. Toggle **Observed motion** to see blue static, orange moving and gray unknown cells. Compare the footprint to the optional scenario markers. The line freezes the original route at the latest report. Amber means the assisted policy would wait. Purple means it would report immediately. The line never shows a replacement plan. No fused scans means the camera, time pairing, calibration or transforms need checking. Inspect the sensor topics with `ros2 bag info crossing`.

Each JSON line includes the plan session and version, receipt time in seconds, remaining polyline, labels, blocking cell count and seconds to the first map that no longer blocks that polyline. A null clearance means none was seen. Only matching plan and progress IDs, the executor's map-specific error message and an overlapping map qualify. This excludes Nav2 aborts with the same code. The geometry uses occupancy above 50 and the executor's 0.49 m radius (override with `--radius`). Unknown grid cells follow the executor's threshold.

* **baseline** reports immediately.
* **fixed** allows the whole budget, up to 10 s.
* **tracker** waits only if every blocking cell is near a tracked footprint moving away and projected to clear by the deadline.
* **assisted** also accepts a recent positive hint for an unknown track. Static tracks and missing coverage still veto waiting.

`avoided` means clearance was observed within the selected budget. `delay_s` measures the extra time until clearance or a detour request. Both are null when the recording ends too early to score that wait. Compare counts of avoided reports for crossings and additional seconds for static cases. The recorded robot can take a detour and change what its sensors see. The comparison cannot establish what would have happened if it had stayed.

## Sensors and optional local inference

Replay reads one robot namespace at a time. It uses the image's optical frame, rectified CameraInfo projection matrix and each beam's transform into odometry. It projects from odometry at image time, accepting up to 75 ms of skew and waiting up to 250 ms of bag time for missing inputs. The sparse 5 cm cells represent observed surfaces at scan height. A low parcel with no lidar return has no inferred position. Multiple substantial depth groups are left unmatched with the color mask. With instance IDs, the tracker can join separated returns from a hand and torso if they share an ID and their combined bounding box has a diagonal of at most 0.6 m. Tracks expire after 0.6 s. A moving label requires at least three observations over 0.2 s and 0.2 m/s displacement rate. A static label requires at least 0.5 s within 5 cm. These are experimental thresholds.

The built-in color mask assumes a single red prop (ID 1). For other robots, record aligned mono8 or mono16 instance masks on `/<robot>/inner/camera/masks` and pass `--masks`. Use the exact image header, zero for background and stable nonzero IDs across frames. Supply rectified RGB and CameraInfo with matching dimensions and optical frame. Remap other topic layouts before recording. Only robot1's camera is bridged in this launch.

### Optional local vision hint

For the single red prop, start Ollama, pull the model and run the node during recording.

```bash
ollama pull qwen3-vl:2b-instruct
ros2 run rmf_layered_map_server_demo motion_hint --ros-args \
  -r __ns:=/robot1/inner -p model:=qwen3-vl:2b-instruct -p timeout_sec:=0.5
```

The node sends a strip of three camera images to the local vision model. The model returns one bounding box per image. Inspect `ros2 topic echo /robot1/inner/motion_hint --once` to see the three `frame_stamps_ns` and `boxes`. Each box is [left, top, right, bottom] measured from the top left on a 0–1000 scale across the entire strip. An empty list means there was no usable result. The node derives `clearing` from those boxes. The model never chooses a route. To suggest waiting, the nearest edge must move away from the image center by at least 1.5% of the frame width in each interval and leave the middle 10% clear. Boxes near a side boundary, invalid responses and timeouts give no positive hint. These thresholds are for the synthetic red target. The camera must be facing along a straight route. Camera turns and a moving door can still give misleading results.

The default endpoint is Ollama on localhost port 11434. To use a local multimodal llama.cpp server instead, add `-p llama_port:=11436` with the port where it is serving the model. For a lower latency trial, start llama-server with matching Qwen3-VL 2B Instruct weights and vision projector, `--image-min-tokens 384 --image-max-tokens 384` and GPU offload. Warm the model before recording. A long timeout is useful for checking a model offline. Replay still rejects hints received after the report or outside the track history and 0.6 s freshness window.

To check fallback behavior, stop the local server or set a very short timeout. Confirm that map updates and blockage reports continue. The assisted policy only consults the hint for an unknown track.
