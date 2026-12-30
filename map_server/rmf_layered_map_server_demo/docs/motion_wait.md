# Waiting before replanning

The replanning demo normally sends a blockage report straight to the path server. Set `policy:=fixed` to give an obstacle up to two seconds to clear, or `policy:=vision` to ask a local vision-language model (VLM) what the obstacle is doing. Only robot1 uses the selected policy.

## Run the demo

For the vision policy, start a local llama.cpp server with a Qwen3-VL 4B Instruct GGUF and its matching vision projector. Replace the two paths with your local files.

```bash
llama-server --host 127.0.0.1 --port 11437 \
  -m /path/to/model.gguf --mmproj /path/to/mmproj.gguf
```

In a sourced ROS 2 workspace, run one policy at a time.

```bash
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py policy:=vision
```

Repeat with `policy:=immediate` and `policy:=fixed`. Neither needs the model server. The existing simple and warehouse scenarios spawn a blocking bar. Use them to check that the robot still replans when the obstacle stays in place.

In another terminal, watch the decisions and model replies.

```bash
ros2 topic echo /robot1/motion/decision
ros2 topic echo /robot1/motion/activity
```

## What to look for

The fixed and vision policies remap the executor's reports to `/robot1/motion/blocked`. The relay forwards a report to `/robot1/plan/error` when a new plan is needed. A Nav2 abort can have the same error code as a map blockage, so only the executor's map reports are eligible for a wait.

With `policy:=vision`, the relay sends one forward camera image when it first sees an occupied cell on the remaining route. This lets inference run during the executor's debounce period. The exact JPEG is available on `/robot1/motion/input/compressed`. The model chooses one of four activities from the subject's pose and surroundings. The relay publishes the corresponding label, inference time in seconds and whether the reply still applies on the activity topic.

* If the obstacle appears to be passing through (`passing`) or briefly stopped (`temporary`), the relay waits for the route to clear. The two-second limit starts when the executor reports the blockage and includes any time still spent waiting for inference.
* For `stationary` or `uncertain`, the relay forwards the report if the route is still blocked. A missing image, failed request or inference timeout also falls back to replanning. The inference deadline is 1.8 seconds from the request.
* A clear map cancels the pending report. A replacement plan invalidates the old report and any pending reply. The relay never removes occupied cells or changes their expiry.

The camera experiment assumes one visible obstruction in front of the robot. A single image can make a pedestrian who is about to move look stationary. The model can also mistake an unrelated pedestrian for the cause of a blockage. The model only affects when the path server hears about the blockage. Nav2 still checks the local costmap.

## Junction experiment

The PR recordings use a separate single-robot Gazebo scene with the same relay. A shelf separates the direct route from a parallel aisle. In the first delivery a pedestrian steps aside. In the second a loaded pallet stays in the same place. The vision recording also shows a trolley with and without a pedestrian. Watch the green RMF plan and the blue robot together to see which aisle the robot takes.

The pedestrian uses [MaleVisitorPhone by Open Robotics](https://app.gazebosim.org/OpenRobotics/fuel/models/MaleVisitorPhone) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), with the animated poses converted to meshes for RViz.
