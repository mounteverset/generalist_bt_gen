# `mission_coordinator` package

The mission_coordinator is responsible for receiving the user request from the
web/chat UI, validating it against the robot capability reasoner, asking the LLM
to select a compatible behavior tree, gathering context, building the payload,
and then dispatching execution to `bt_executor`. The reasoner may use
`llm_interface` to extract mission requirements, but the capability gate remains
inside `mission_reasoner`.
After tree selection, the coordinator calls the `bt_executor` action server with
that tree ID. The generated JSON payload populates the executor blackboard. Route
payloads use `waypoints` for map-frame `x,y,yaw` values and `gps_waypoints` for
latitude/longitude values.

The mission coordinator should have the possibility to be somewhat configurable during run-time with dynamic reconfigure by the user interface. E.g. the LLM provider should be changeable by the UI, it should exist an option to toggle if the mission_coordinator waits for an acknowledge by the user before sending an action goal to execute a BT. Also at some point we want to use memori inside of the LLM interface app, this should also be an option to select or de-select.

## Parameters & Defaults

Default values live in `config/mission_coordinator_params.yaml` and can be supplied via `--ros-args --params-file`. Key parameters:

| Parameter | Description | Default |
| --- | --- | --- |
| `mission_action_name` | Action name exposed to the UI (`MissionCommand.action`). | `/mission_coordinator/execute_tree` |
| `status_service` | Service endpoint for mission state snapshots (`GetMissionState.srv`). | `/mission_coordinator/status` |
| `control_service` | Service endpoint for operator/runtime controls (`MissionControl.srv`). | `/mission_coordinator/control` |
| `llm_plan_service` | Service to request BT XML/subtree plans from `llm_interface`. | `/llm_interface/plan_subtree` |
| `mission_reasoner_service` | Service that validates a mission before BT selection. | `/mission_reasoner/validate_mission` |
| `bt_executor_action` | Action client target on the BT executor. | `/bt_executor/execute_tree` |
| `context_snapshot_service` | Optional sensor-context capture service. | `/context_gatherer/snapshot` |
| `status_topic` | Status text published for UI consumption. | `/mission_coordinator/status_text` |
| `active_subtree_topic` | Current subtree identifier being executed. | `/mission_coordinator/active_subtree` |
| `operator_decision_service` | Alias service for operator approve/reject; pending plans include a coordinator-specific endpoint to avoid conflicts across duplicate launches. | `/mission_coordinator/operator_decision` |
| `enable_context_snapshot` | Toggle context gathering before LLM call. | `true` |
| `enable_mission_reasoner` | Toggle the hard pre-selection capability gate. | `true` |
| `require_operator_accept` | If true, wait for UI acknowledgement before running BT (can be bypassed per mission with `context_json.auto_execute=true`). | `true` |
| `demo_mode` | Skip ROS calls and emit mock responses (dev aid). | `true` |
| `llm_timeout_sec` | Timeout for the `mission_reasoner` validation call; keep it above the reasoner's `llm_extraction_timeout_sec`. On timeout the mission is refused. | `60.0` |
| `selection_timeout_sec` | Timeout for behavior-tree selection service before local fallback. | `15.0` |
| `payload_timeout_sec` | Timeout for the `CreatePayload` call. Payload generation can make several LLM requests (each up to `llm_interface` `payload_timeout_sec`), so keep this well above that value. On timeout the mission fails. | `300.0` |
| `bt_timeout_sec` | Timeout for BT executor action. | `120.0` |
| `spin_period_sec` | Main executor spin period. | `0.1` |
| `transcript_directory` | Directory for mission transcripts/logs. | `~/.generalist_bt/mission_logs` |
| `tree_metadata_file` | Behavior-tree metadata. An explicit path can override the package-relative default. | Installed `mission_coordinator/config/tree_metadata.yaml` |

## Selectable tree catalogue

| Tree | Route mode | Mission |
| --- | --- | --- |
| `temperature_logging.xml` | map-frame `waypoints` | navigation + temperature |
| `gps_waypoint_navigation.xml` | geographic `gps_waypoints` | plain GPS/OSM route |
| `gps_temperature_logging.xml` | geographic `gps_waypoints` | GPS route + temperature |
| `blueboat_temperature_logging.xml` | geographic `gps_waypoints` | MAVROS route + probe depth + water temperature |
| `navigate_and_photograph.xml` | geographic `gps_waypoints` | navigation + photos |
| `find_and_drive_to_nearest_object.xml` | FindAnything map-frame `waypoints` plus optional OSM `gps_waypoints` | GPS access leg + object navigation |
| `explore_area.xml` | geographic `gps_waypoints` plus optional area overlays | OSM/satellite-guided area exploration |

The BlueBoat tree verifies raw GPS, switches ArduRover from `HOLD` to `GUIDED`,
arms it, and confirms the state before streaming global setpoints at 5 Hz.

The authoritative metadata and payload contracts are in
`config/tree_metadata.yaml`; configured selection descriptions are in
`config/mission_coordinator_params.yaml`. The same IDs are retained in the
in-code fallback so invalid parameter input does not collapse the catalogue.
`360_rgb_sweep.xml` is internal to context gathering and is not selectable.
