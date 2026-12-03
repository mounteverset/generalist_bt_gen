# BT_executor 

This package extends behaviortree.ros2 `TreeExecutionServer` in
`GeneralistBehaviorTreeServer`. The mission coordinator sends the selected tree
ID and a JSON payload; the executor mirrors payload fields onto the BT
blackboard before ticking the tree.

Overriding the following methods with the following purpose:

| Method | Purpose |
| --- | --- |
| `void onTreeCreated(BT::Tree& tree)` | Parse the goal payload JSON, store it as `user_command`, seed the waypoint queue + logfile path on the blackboard. | 
| `std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus status)` | Publishes textual status + currently active node and optionally halts the tree when failures are not auto-restarted. | 
| `void onTreeExecutionCompleted(BT::NodeStatus status, bool was_cancelled)` | Publishes a final status string and forwards an actionable result back to mission clients. | 
| `std::optional<std::string> onLoopFeedback()` | Lightweight feedback hook used by the UI to display executor state. | 

Mission payloads are parsed centrally in `executor_utils.*`: all top-level JSON keys are mirrored onto the BT blackboard (nested objects are flattened using dot-notation), so LLM-authored behavior trees can rely on payload-provided parameters without additional C++ glue. Specialized helpers (e.g., waypoint queue extraction) also live there to keep the action server compact.

--- 

### ROS node

bt_executor_node -> Creates an instance of the Action Server Class and spins it

## Action plugin import and BT bundles

We import the robot skills from the `robot_actions` plugin library which extends BT.CPP with ROS 2 action/service nodes (`MoveTo`, `LogTemperature`, ...). The directories holding `.so` plugins are provided through the `plugin_directories` parameter (see below). Behavior tree XML bundles live under `trees/` in this package and are made discoverable through the `behavior_trees` parameter.

## Parameters

Default configuration lives in `config/bt_executor_params.yaml` and can be loaded via:

```bash
ros2 run bt_executor bt_executor_node --ros-args --params-file $(ros2 pkg prefix bt_executor)/share/bt_executor/config/bt_executor_params.yaml
```

Key parameters:

| Name | Description | Default |
| --- | --- | --- |
| `action_name` | Action server name exposed to mission coordinator. | `/bt_executor/execute_tree` |
| `plugin_directories` | Additional directories scanned for ROS BT plugins. Accepts absolute paths or `package/subfolder` entries resolved relative to the package prefix. | `["robot_actions/lib"]` |
| `nav2_action_name` | Default action server name used by the `MoveTo` BT node (can still be overridden per-node via the `action_name` input port). | `"/navigate_to_pose"` |
| `nav2_follow_gps_waypoints_action_name` | Default action server name used by the `MoveToGPS` BT node. | `"/follow_gps_waypoints"` |
| `waypoint_marker_topic` | Transient-local MarkerArray published by `PublishWaypointMarkers`. | `"/mission_coordinator/waypoint_markers"` |
| `waypoint_marker_map_frame` / `waypoint_marker_gps_frame` | Default frames for Cartesian payload points and `/fromLL` results. | `"target/map"`, `"target/odom"` |
| `waypoint_marker_from_ll_service` / `waypoint_marker_conversion_timeout_ms` | GPS conversion service and best-effort visualization timeout. | `"/fromLL"`, `2000` ms |
| `waypoint_marker_line_width` / `waypoint_marker_arrow_scale_{x,y,z}` / `waypoint_marker_label_height` | RViz route line, arrow, and number-label sizes in meters. | `0.08`, `[0.65, 0.18, 0.18]`, `0.35` |
| `log_temperature_service_name` / `take_photo_image_topic` / `get_current_pose_pose_topic` / `distance_traveled_odom_topic` / `get_current_pose_odom_topic` | Default service/topic names used by the respective `robot_actions` sensing nodes. `TakePicture`/`TakePhoto`, `DistanceTraveled`, and `GetCurrentPose` can override image/pose/odometry topics with input ports. | `"/log_temperature"`, `"/okvis/rgb2/image_raw"`, `"/pose"`, `"/target/odometry/fused"`, `"/target/odometry/fused"` |
| `allowed_output_roots` | Directories that `LogTemperature` (`logfile_path`) and `TakePicture`/`TakePhoto` (`output_directory`) may write to. Paths are resolved (`..`, symlinks, leading `~`) before the check; anything outside fails the node. `filename_prefix` must not contain `/` or `..`. | `["/tmp", "~/.generalist_bt"]` |
| `behavior_trees` | List of `package/subfolder` entries that contain BT XML files to pre-register. | `["bt_executor/trees"]` |
| `status_topic` / `active_node_topic` | Topics publishing textual status + active subtree for UI/mission coordinator. | `/mission_coordinator/status_text`, `/mission_coordinator/active_subtree` |
| `enable_debug_logging` | Enables verbose BT execution logs (per-tick blackboard dump + robot action debug traces). Keep `false` for normal operation. | `false` |

## Launching

Use the provided launch file to start the executor with the default configuration:

```bash
ros2 launch bt_executor bt_executor.launch.py
```

This loads `config/bt_executor_params.yaml`, which points the server at the tree bundle (`trees/`) and registers the `robot_actions` plugin library discovered under `robot_actions/lib`.

## Tree bundle

| Tree | Route contract | Role |
| --- | --- | --- |
| `temperature_logging.xml` | map-frame `waypoints` | Selectable route + temperature |
| `gps_waypoint_navigation.xml` | geographic `gps_waypoints` | Selectable GPS route |
| `gps_temperature_logging.xml` | geographic `gps_waypoints` | Selectable GPS route + temperature |
| `navigate_and_photograph.xml` | geographic `gps_waypoints` | Selectable route + RGB capture |
| `find_and_drive_to_nearest_object.xml` | FindAnything map-frame `waypoints` plus optional OSM `gps_waypoints` | GPS access leg followed by object navigation |
| `explore_area.xml` | geographic `gps_waypoints` plus optional area overlays | Selectable OSM/satellite-guided GPS exploration route |
| `360_rgb_sweep.xml` | pose/camera options | Internal context routine |

Every bundled tree starts with `PublishWaypointMarkers`. Route trees visualize
their payload as numbered arrows and a line, while trees without waypoint input
clear markers from the preceding mission. In RViz, add the configured topic as
a MarkerArray display; use `target/map` as the fixed frame when SLAM is active.

## Temperature Logging Tree (`trees/temperature_logging.xml`)

The default behavior tree, `temperature_logging.xml`, executes a waypoint
temperature logging mission:

1. `ParseWaypoints` converts the payload's `waypoints` string (loaded onto the blackboard by `onTreeCreated`) into a `BT::SharedQueue<std::string>` called `waypoint_queue`.
2. `LoopString` iterates over `waypoint_queue`, handing each `"x,y,yaw"` entry to its child subtree.
3. Each iteration runs `MoveTo` with the current waypoint string, proxying to the Nav2 `NavigateToPose` action.
4. After reaching the waypoint, `LogTemperature` triggers a telemetry logging service call using the `logfile_path` also injected via the payload.

Mission payloads may provide waypoints either as arrays (e.g. `[1.0, 2.0, 0.0]`), objects (`{"x": 1.0, "y": 2.0, "yaw": 0.0}`), or ready-to-use `"x,y,yaw"` strings—the executor normalizes them into a string queue for the tree.

## GPS waypoint trees

`trees/gps_waypoint_navigation.xml` handles a plain geographic route.
`trees/gps_temperature_logging.xml` uses the same GPS route mechanism and adds
a temperature sample after each point.
`trees/explore_area.xml` sends its complete area route in one
`FollowGPSWaypoints` goal so Nav2 can continue past an unreachable point when
its `stop_on_failure` parameter is false.

These geographic trees keep geographic coordinates separate from map-frame coordinates.
`ParseGpsWaypoints` validates queued GPS trees, while `MoveToGPS` accepts either
one `gps_pose` or a complete semicolon-separated `gps_poses` route. Accepted
point formats are `"lat,lon"`, `"lat,lon,yaw"`, and
`"lat,lon,altitude,yaw"`.
Latitude/longitude is intentionally invalid in the generic `waypoints` field,
which is reserved for map-frame meters.

The Nav2 waypoint follower must be active and its `/fromLL` conversion service
must be backed by a correctly configured global localization pipeline. A mock
GPS fix alone is not enough to execute geographic navigation safely.

## Context sweep tree (`trees/360_rgb_sweep.xml`)

`360_rgb_sweep.xml` reads the current pose with `GetCurrentPose`, falling back
to odometry when the pose topic is silent. It captures an RGB image at the
starting heading, rotates in place in 60-degree steps using that pose's frame,
captures five more images, and returns to the starting heading.

Optional payload keys are `pose_topic`, `pose_timeout_ms`, `odom_topic`,
`odom_timeout_ms`, `camera_topic`, `photo_output_directory`, and
`image_timeout_ms`.
