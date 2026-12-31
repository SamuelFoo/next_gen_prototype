# Waiting before replanning

The replanning demo normally sends a blockage report straight to the path server. Set `policy:=fixed` to give an obstacle up to two seconds to clear, or `policy:=vision` to ask a local vision-language model (VLM) what the obstacle is doing. Only robot1 uses the selected policy.

## Run the junction demo

For `pedestrian` and `moving_trolley`, download the pedestrian once into the Gazebo Fuel cache. The other two cases work without the download.

```bash
gz fuel download -u https://fuel.gazebosim.org/1.0/OpenRobotics/models/MaleVisitorPhone/1
```

In a sourced ROS 2 workspace, launch one delivery at a time. Gazebo runs the simulation and RViz shows the robot camera, the RMF plan in green and lidar returns in orange.

```bash
ros2 launch rmf_layered_map_server_demo replan_obstacle.launch.py \
  scenario:=junction policy:=fixed obstacle:=pedestrian
```

The blue triangle is the robot. The star moves from the starting point to the delivery goal when the first plan arrives. A shelf separates the direct route from a longer bypass. Watch which aisle the robot takes. Close RViz before starting the next delivery.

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

## How the robot decides

The vision policy sends one camera image when the plan executor confirms a blockage on the remaining route. The prompt asks what the obstacle is likely to do next and whether someone is using or moving it. You can inspect the JPEG on `/robot1/motion/input/compressed`. The `/robot1/motion/activity` topic reports the label, inference time in seconds, and whether the reply still applies.

* For `passing` or `temporary`, the robot waits up to two seconds for the route to clear. The timer starts when the executor reports the blockage and includes inference time.
* For `stationary` or `uncertain`, the robot requests a new plan if the route is still blocked. A missing frame, failed request, or inference timeout (1.8 seconds) has the same effect.

The junction demo remaps only the plan executor's reports to `/robot1/motion/blocked`. The relay forwards them to `/robot1/plan/error` when a new plan is needed. Nav2 aborts go directly to the path server even though they use the same error code. When the route clears, the executor publishes the affected `PlanId` on `/robot1/plan/cleared`. This cancels the wait for that plan. A new plan invalidates pending replies.

The demo assumes one visible obstruction ahead of the robot. The model can mistake an unrelated pedestrian for the obstruction. Its reply only affects when the robot requests a new plan. The map and Nav2's local collision checks stay active throughout the wait.

## Simulation assets

The junction uses the package's single-room map, the TurtleBot3 model from `nav2_minimal_tb3_sim` and [MaleVisitorPhone by Open Robotics](https://app.gazebosim.org/OpenRobotics/fuel/models/MaleVisitorPhone) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Gazebo's Python system loader animates the crossing. The demo converts the pedestrian poses to RViz meshes at startup. Only the display uses the simulated poses on `/aisle/scene`.
