# Waiting before replanning

The replanning demo normally sends a blockage report straight to the path server. Set `policy:=fixed` to give an obstacle up to two seconds to clear, or `policy:=vision` to ask a local vision-language model (VLM) what the obstacle is doing. Only robot1 uses the selected policy.

## Run the junction demo

In a sourced ROS 2 workspace, launch one delivery at a time. Gazebo runs the simulation and RViz shows the robot camera, the RMF plan in green and lidar returns in orange.

```bash
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py \
  scenario:=junction policy:=fixed obstacle:=pedestrian
```

The robot starts at Pickup and heads to Dispatch. A shelf separates the direct route from a longer bypass. Watch which aisle the blue robot takes. Close RViz before starting the next delivery.

* `obstacle:=pedestrian` starts with a pedestrian looking at a phone before stepping aside.
* `obstacle:=pallet` leaves a loaded pallet in the aisle.
* `obstacle:=moving_trolley` moves the trolley and pedestrian across the aisle.
* `obstacle:=parked_trolley` leaves the same trolley unattended.

Repeat with `policy:=immediate` to report the blockage straight away. Both `immediate` and `fixed` work without a model server. The existing `simple` and `warehouse` scenarios still use a blocking bar.

## Run with a local VLM

For the vision policy, start a local llama.cpp server with a Qwen3-VL 4B Instruct GGUF and its matching vision projector. Replace the two paths with your local files.

```bash
llama-server --host 127.0.0.1 --port 11437 \
  -m /path/to/model.gguf --mmproj /path/to/mmproj.gguf
```

In another terminal, run the same crossing with the vision policy.

```bash
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py \
  scenario:=junction policy:=vision obstacle:=pedestrian
```

RViz shows the image sent to the model, its reply and the decision. The reply can vary with the camera frame and model. For example, a parked trolley can be mistaken for one passing through the aisle.

To inspect the decisions and model replies directly, run these commands in separate terminals.

```bash
ros2 topic echo /robot1/motion/decision
ros2 topic echo /robot1/motion/activity
```

## What to look for

The junction demo routes all three policies through the relay so RViz can show the decision. The launch file remaps the executor's reports to `/robot1/motion/blocked`. The relay forwards a report to `/robot1/plan/error` when a new plan is needed. A Nav2 abort can have the same error code as a map blockage, so only the executor's map reports are eligible for a wait.

With `policy:=vision`, the relay sends one forward camera image when it first sees an occupied cell on the remaining route. This lets inference run during the executor's debounce period. The exact JPEG is available on `/robot1/motion/input/compressed`. The model uses the subject's pose and surroundings to reply with a single activity label. The relay publishes that label unchanged on `/robot1/motion/activity` along with the inference time in seconds and whether the reply still applies.

* If the obstacle appears to be passing through (`passing`) or briefly stopped (`temporary`), the relay waits for the route to clear. The two-second limit starts when the executor reports the blockage and includes any time still spent waiting for inference.
* For `stationary` or `uncertain`, the relay forwards the report if the route is still blocked. A missing image, failed request or inference timeout also falls back to replanning. The inference deadline is 1.8 seconds from the request.
* A clear map cancels the pending report. A replacement plan invalidates the old report and any pending reply. The relay never removes occupied cells or changes their expiry.

The camera experiment assumes one visible obstruction in front of the robot. A single image can make a pedestrian who is about to move look stationary. The model can also mistake an unrelated pedestrian for the cause of a blockage. The model only affects when the path server hears about the blockage. Nav2 still checks the local costmap.

## Simulation assets

The junction uses the package's single-room map, the TurtleBot3 meshes from `nav2_minimal_tb3_sim` and [MaleVisitorPhone by Open Robotics](https://app.gazebosim.org/OpenRobotics/fuel/models/MaleVisitorPhone) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Gazebo's Python system loader animates the crossing. The demo converts the pedestrian poses to RViz meshes at startup. Only the display uses the simulated poses on `/aisle/scene`.
