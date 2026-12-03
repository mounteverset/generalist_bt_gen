# Generalist BT Gen Architecture

This document describes the implementation currently present in the repository. It
separates implemented runtime behavior from planned extension points so that the
mission flow is not confused with future tree-regeneration work.

## Overview

`generalist_bt_gen` is a ROS 2 Jazzy stack for running natural-language robot
missions through a mission coordinator, a deterministic mission reasoner, an LLM
payload layer, a context-gathering node, and a BehaviorTree.ROS2 executor.

The implemented flow is:

1. A user submits a command through the CLI or web UI.
2. `mission_coordinator` accepts a `MissionCommand` action goal.
3. `mission_coordinator` asks `mission_reasoner` to validate the command against
   the robot system description and BT catalogue capabilities. When enabled,
   `mission_reasoner` first asks `llm_interface` to extract structured mission
   requirements, then applies deterministic validation to those requirements.
4. If the mission is accepted, `mission_coordinator` asks `llm_interface` to
   choose one compatible known behavior tree.
5. `mission_coordinator` asks `context_gatherer` for the context required by that
   tree.
6. `mission_coordinator` asks `llm_interface` to turn that context into a
   blackboard payload.
7. `mission_coordinator` asks `plan_reviewer` to review the payload. A rejected
   plan is regenerated automatically (up to `plan_review_max_refinements`), and a
   plan with a deterministic safety finding is never executed (see
   [Plan Review](#plan-review)).
8. If operator approval is required, the pending plan is published and the
   coordinator waits for approval, rejection, or abort.
9. After approval, `mission_coordinator` sends an `ExecuteTree` goal to
   `bt_executor`.
10. `bt_executor` creates and ticks the selected BehaviorTree.CPP tree, loads the
    JSON payload into the blackboard, and returns the final BT node status.

If the reasoner returns a clarification question or refusal, the mission ends
before BT selection, context gathering, payload generation, or execution.

The executor does not currently synthesize, merge, reload, or regenerate behavior
trees after failures. `PlanSubtree.srv` exists and `llm_interface` serves it, but
the current mission coordinator runtime does not call it.

## Runtime Components

| Package | Implemented responsibility | Important interfaces |
| --- | --- | --- |
| `generalist_bringup` | Launches the integrated stack: `bt_executor`, `llm_interface` unless demo mode is enabled, `context_gatherer`, map helper nodes, `mission_coordinator`, one UI, and a dummy temperature service node. | `launch/generalist_bringup.launch.py`, `config/bt_executor_params.yaml` |
| `user_interface` | Provides CLI and FastAPI/uvicorn web UIs. Both use `MissionGateway` to send mission goals to `mission_coordinator`, query mission state, send approve/reject/abort commands, subscribe to status topics, and display pending plan previews. The UI does not call `bt_executor` directly. | `MissionCommand.action`, `GetMissionState.srv`, `MissionControl.srv`, `OperatorDecision.srv`, `/mission_coordinator/status_text`, `/mission_coordinator/active_subtree`, `/mission_coordinator/pending_plan` |
| `mission_coordinator` | Owns the runtime orchestration. It exposes `/mission_coordinator/execute_tree`, tracks one active mission session, selects a tree, gathers context, builds a payload, waits for optional operator approval, supports payload refinement after rejection, dispatches to `bt_executor`, and maps the BT result into a mission result. | Action server: `/mission_coordinator/execute_tree`. Clients: `/llm_interface/select_behavior_tree`, `/context_gatherer/gather`, `/llm_interface/create_payload`, `/bt_executor/execute_tree`. Services: `/mission_coordinator/status`, `/mission_coordinator/control`, `/mission_coordinator/operator_decision` plus per-process operator-decision alias. |
| `mission_reasoner` | Validates mission commands before BT selection. It optionally asks `llm_interface` to extract structured requirements, then compares those requirements plus deterministic command rules against the configured system description and BT metadata. It returns accept, clarification, or refusal and can narrow the BT candidate list. | Service: `/mission_reasoner/validate_mission`. Client: `/llm_interface/extract_mission_requirements`. Config: `config/system_description.yaml`, `config/tree_metadata.yaml`. |
| `llm_interface` | Provides LangChain-backed requirement extraction, selection, and payload services. Requirement extraction maps free-form commands into structured capability requirements. Selection chooses from the configured tree catalog. Payload generation maps context plus a subtree contract into blackboard JSON, with optional multimodal image attachments and optional schema normalization. If configured LLM calls fail, selection and payload generation have heuristic fallbacks. | Services: `/llm_interface/extract_mission_requirements`, `/llm_interface/select_behavior_tree`, `/llm_interface/create_payload`, `/llm_interface/plan_subtree`. Providers implemented in code: Gemini, OpenAI, OpenRouter. |
| `plan_reviewer` | Reviews a generated payload before the operator sees it. It renders the route onto the selected satellite or SLAM map, runs deterministic safety checks (OSM stairways, allowed polygon, water geofence, blocked/exclusion regions, off-map and outside-area waypoints), and optionally asks an LLM for a multimodal review. Returns pass, warn, or reject with findings and a recommended action. | Service: `/plan_reviewer/review_plan` (`ReviewPlan.srv`). Config: `config/plan_reviewer_params.yaml`, `plan_reviewer` section of `llm_interface_params.yaml`. |
| `context_gatherer` | Serves a `GatherContext` action. It subscribes to robot state and sensor topics, captures requested context keys, saves image/map/OSM artifacts under `/tmp/context_gatherer` by default, and returns structured JSON plus attachment URIs. It also calls helper services for annotated SLAM maps, satellite-map annotation/fetching, and FindAnything object-location lookup, and queries Overpass directly for route-relevant OpenStreetMap geometry. | Action server: `/context_gatherer/gather`. Inputs include `/target/odometry/fused`, optional pose covariance, GPS, RGB/depth camera topics, battery state, map topic, and `/language_processor/find_object_locations`; external inputs include MapTiler and Overpass. |
| `bt_executor` | Subclasses `BT::TreeExecutionServer`. It loads BT XML and robot action plugins, exposes `/bt_executor/execute_tree`, creates a fresh `BT::Tree` for each action goal, seeds the blackboard from the goal payload, publishes textual status and active tree root name, and returns the final BT result. | Action server: `/bt_executor/execute_tree`. Publishes `/mission_coordinator/status_text` and `/mission_coordinator/active_subtree`. Loads XML from `bt_executor/trees` and plugins from `robot_actions/lib`. |
| `robot_actions` | BehaviorTree.CPP/BehaviorTree.ROS2 plugins used by the XML trees. Current registered nodes include map-frame `MoveTo`/`ParseWaypoints`, geographic `MoveToGPS`/`ParseGpsWaypoints`, `TakePicture`/`TakePhoto`, `GetCurrentPose`, `DistanceTraveled`, `LogTemperature`, and `RestartNode`. FindAnything is planning context and is not registered as a BT action. | Nav2 `NavigateToPose` and `FollowGPSWaypoints`, RGB image and odometry topics, trigger-style ROS services, blackboard ports. |
| `gen_bt_interfaces` | Custom action/service contracts shared by Python and C++ packages. | `MissionCommand`, `GatherContext`, `CreatePayload`, `SelectBehaviorTree`, `PlanSubtree`, `GetMissionState`, `MissionControl`, `OperatorDecision`, and related services. |

There is no implemented `bt_updater` package in the current repository.

## Tree Catalog and Metadata

The mission coordinator selects from a configured catalog, not by scanning all XML
files at runtime. The configured catalog is first filtered by `mission_reasoner`
using static capability metadata.

`config/tree_metadata.yaml` and
`src/mission_coordinator/config/mission_coordinator_params.yaml` contain the
seven mission-selectable tree IDs. `blueboat_temperature_logging.xml` requires
`locomotion.water_surface`, so `mission_reasoner` filters it out when the Husky
system description is active (and the Husky trees out for the BlueBoat
description). Each selectable ID has a matching XML file in
`src/bt_executor/trees`. `360_rgb_sweep.xml` is also bundled there, but is an
internal context-capture routine and is intentionally absent from the selectable
mission catalogue.

The coordinator reads metadata to decide:

- `mission_intents` and `required_capabilities`: passed to `mission_reasoner`.
- `context_requirements`: passed to `context_gatherer`.
- `blackboard_contract`: passed to `llm_interface/create_payload`.

## Implemented Behavior Trees

| Tree | Catalogue role | Route contract | Main robot actions |
| --- | --- | --- | --- |
| `temperature_logging.xml` | Selectable | `waypoints`: map-frame `x,y,yaw` | `MoveTo`, `LogTemperature` |
| `gps_waypoint_navigation.xml` | Selectable | `gps_waypoints`: `lat,lon`, `lat,lon,yaw`, or `lat,lon,altitude,yaw` | `MoveToGPS` |
| `gps_temperature_logging.xml` | Selectable | `gps_waypoints`, plus optional `logfile_path` | `MoveToGPS`, `LogTemperature` |
| `blueboat_temperature_logging.xml` | Selectable (BlueBoat only) | WGS84 `gps_waypoints`, plus probe depth and `logfile_path` | `SetMavrosMode`/`SetMavrosArm`, `ParseGpsWaypoints`, `MoveToGlobalSetpoint`, `SetDepth`, `LogTemperature` |
| `navigate_and_photograph.xml` | Selectable | `gps_waypoints`: geographic latitude/longitude | `MoveToGPS`, `DistanceTraveled`, `TakePhoto` |
| `find_and_drive_to_nearest_object.xml` | Selectable | FindAnything map-frame `waypoints` and optional OSM `gps_waypoints` | `MoveToGPS`, `ParseWaypoints`, `MoveTo` |
| `explore_area.xml` | Selectable | geographic `gps_waypoints`, plus optional `area_polygon_geo` and `frontiers_geo` | `ParseGpsWaypoints`, `MoveToGPS` |
| `360_rgb_sweep.xml` | Internal context routine | current pose plus camera/output options | `GetCurrentPose`, `MoveTo`, `TakePhoto` |

Map-frame routes and geographic routes deliberately use different blackboard
keys and parsers. The generic `waypoints` contract rejects latitude/longitude so
geographic values cannot be silently sent to `NavigateToPose`. Geographic trees
preserve latitude/longitude in `gps_waypoints`; `ParseGpsWaypoints` validates
each point and `MoveToGPS` sends it to Nav2 `FollowGPSWaypoints`.

`GeneralistBehaviorTreeServer::onTreeCreated` sets:

- `user_command` to the raw `ExecuteTree.Goal.payload` string.
- `logfile_path` to `/tmp/mission_temp_log.txt` before loading payload values.
- each top-level and nested JSON payload value into the BT blackboard.

If the payload contains a route field, it is written under its contract key:
`waypoints` for map-frame trees or `gps_waypoints` for geographic trees.

## Runtime Flow

```mermaid
sequenceDiagram
    actor User
    participant UI as user_interface
    participant MC as mission_coordinator
    participant R as mission_reasoner
    participant LLM as llm_interface
    participant Rev as plan_reviewer
    participant Ctx as context_gatherer
    participant Exec as bt_executor
    participant BT as robot_actions / BT plugins

    User->>UI: Natural-language command
    UI->>MC: MissionCommand goal(command, session_id, context_json)
    MC->>MC: Reject goal if another session is active

    alt demo_mode true
      MC-->>UI: MissionCommand result: Demo mission acknowledged
    else normal runtime
      MC->>R: ValidateMission(command, context_json, tree_catalog_json)
      opt LLM requirement extraction enabled
        R->>LLM: ExtractMissionRequirements(command, capability catalog, tree catalog)
        LLM-->>R: required_capabilities + constraints + ambiguities
      end
      R-->>MC: ACCEPT + candidate_trees / CLARIFY / REFUSE

      alt clarification or refusal
        MC-->>UI: MissionCommand result accepted=false
      else accepted
      MC->>LLM: SelectBehaviorTree(user_command, candidate_trees, descriptions)
      LLM-->>MC: selected_tree or no match

      alt no selected tree
        MC-->>UI: MissionCommand result accepted=false
      else selected tree
        MC->>Ctx: GatherContext goal(session_id, selected_tree, context_requirements, geo_hint)
        Ctx-->>MC: context_json + attachment_uris
        MC->>LLM: CreatePayload(subtree_id, command, contract, context_json, attachments)
        LLM-->>MC: payload_json + reasoning + tool_trace_json
        MC->>Rev: ReviewPlan(payload, context, contract)
        Rev-->>MC: pass / warn / reject + findings + recommended_action
        opt review rejected (up to plan_review_max_refinements)
          MC->>LLM: CreatePayload with review findings as feedback
          LLM-->>MC: revised payload_json
          MC->>Rev: ReviewPlan(revised payload)
        end
        MC->>MC: End mission as failed if a deterministic guard or "block" remains

        opt operator approval required
          MC-->>UI: Publish pending plan JSON
          UI->>MC: OperatorDecision or MissionControl approve/reject/abort
          alt rejected with feedback
            MC->>LLM: CreatePayload with the existing context, rejected plan, and feedback
            LLM-->>MC: revised payload_json
            MC->>Rev: ReviewPlan(revised payload)
            Rev-->>MC: review result (blocked plans end the mission)
            MC-->>UI: Publish revised pending plan
          end
        end

        MC->>Exec: ExecuteTree goal(target_tree=selected_tree, payload=payload_json)
        Exec->>Exec: createTree(target_tree), onTreeCreated(), attach Groot2Publisher
        loop tick until terminal status or cancel
          Exec->>BT: tickExactlyOnce()
          BT-->>Exec: RUNNING / SUCCESS / FAILURE
          Exec-->>MC: ExecuteTree feedback message
          Exec-->>UI: status_text and active_subtree topics
        end
        Exec-->>MC: ExecuteTree result(node_status, return_message)
        MC-->>UI: MissionCommand result(accepted = node_status SUCCESS and not aborted)
      end
      end
    end
```

Important runtime details:

- `mission_coordinator` handles one active mission at a time.
- `mission_reasoner` is a hard pre-selection gate. When enabled, an unavailable
  reasoner service causes the coordinator to fail closed.
- Operator approval is enabled by default. UI clients can bypass it per goal by
  setting `auto_execute=true` in the goal context JSON.
- A plan whose review contains a deterministic safety finding (any finding with a
  `guard` key, e.g. `osm_steps`, `allowed_polygon`, `water_geofence`,
  `blocked_or_exclusion_region`) or a reviewer `recommended_action` of `block` is
  never executed or offered for approval. The check runs after the automatic
  review refinements and again after every operator refinement; a blocked plan
  ends the mission as failed with the finding descriptions as the message.
- A rejected plan with feedback does not change the BT XML and does not gather
  context again: it reuses the context gathered for the mission and runs another
  payload-generation and plan-review pass for the same selected tree.
- Abort during BT execution calls `cancel_goal_async()` on the active
  `ExecuteTree` goal. Abort during mission validation, tree selection, context
  gathering, payload generation, or plan review cancels the pending request and
  ends the mission as canceled. A `MissionCommand` cancel request is handled the
  same way.
- Every coordinator service call has a timeout (`llm_timeout_sec` for the
  mission reasoner, `selection_timeout_sec`, `payload_timeout_sec`,
  `plan_review_timeout_sec`), so an unresponsive service cannot block the
  coordinator.
- On BT `FAILURE`, `bt_executor` aborts the `ExecuteTree` action result and
  publishes "Mission failed. Awaiting mission coordinator instructions." It does
  not invoke an LLM, update XML, or restart itself.
- The active-subtree topic is used inconsistently by design today: the mission
  coordinator publishes high-level phases or selected tree IDs, while
  `bt_executor` publishes the root node name of the running BT.

## Plan Review

When `enable_plan_review` is true (default), `mission_coordinator` calls
`/plan_reviewer/review_plan` after every generated or refined payload, with a
`plan_review_timeout_sec` timeout. `plan_reviewer` renders the route onto the map
preview chosen for the plan and combines two kinds of findings:

- Deterministic findings, each with a `guard` key: OSM stairways near a GPS leg
  (`osm_steps`, including the leg from the robot's `GPS_FIX`), waypoints outside
  the allowed polygon or water geofence, inside blocked or exclusion regions, off
  the rendered map, or outside the requested exploration polygon. A geofence that
  cannot be evaluated because coordinates cannot be converted is reported as
  `geofence_unverifiable`.
- An optional multimodal LLM review. It can add findings but cannot override the
  deterministic ones; any deterministic finding makes the review `reject`.

A `reject` triggers up to `plan_review_max_refinements` automatic payload
regenerations that use the review summary and findings as feedback. If a
deterministic guard finding or a `block` recommendation remains after that, or
after any later operator refinement, the mission ends as failed and the plan is
never offered for approval. `warn`, `error`, or an LLM-only `reject` sends the
plan to the operator even when `auto_execute` is set.

## LLM Behavior

`llm_interface` currently implements four services:

- `ExtractMissionRequirements`: converts the free-form mission command into
  structured capability requirements, mission intents, constraints, and
  ambiguities for `mission_reasoner`. The reasoner remains the final
  deterministic gate.
- `SelectBehaviorTree`: chooses one tree from the supplied catalog. It calls the
  configured LangChain provider when enabled and falls back to the first tree if
  the model is unavailable or returns an invalid choice.
- `CreatePayload`: builds blackboard JSON from context, tree contract, operator
  feedback, prior rejected payloads, and optional image attachments. It can
  coerce route variants into either the map-frame `waypoints` contract or the
  geographic `gps_waypoints` contract and optionally ask a normalizer model to
  repair schema mismatches.
- `PlanSubtree`: returns a templated default BT XML string. This is a stub and is
  not wired into the current mission execution path.

Implemented provider adapters are Gemini, OpenAI, and OpenRouter. The current
configuration uses OpenRouter for selection, payload generation, and payload
normalization. There is no Anthropic Claude adapter and no MCP tool execution in
the current implementation, though `tool_trace_json` fields and planning notes
leave room for that later.

## Context Gathering

`context_gatherer` accepts requirement strings and maps them to handlers. Current
implemented requirements include:

- `ROBOT_POSE`
- `RGB_IMAGE`
- `DEPTH_IMAGE`
- `BATTERY_STATE`
- `GPS_FIX`
- `ANNOTATED_SLAM_MAP_IMAGE`
- `SATELLITE_MAP` and `SATELLITE_TILE`
- `OSM_CONTEXT`
- `FIND_ANYTHING`

Unknown requirement strings are logged and skipped. The action result can still
succeed with whatever context was collected.

`find_and_drive_to_nearest_object.xml` requests `GPS_FIX`, `OSM_CONTEXT`,
`SATELLITE_MAP`, `RGB360SWEEP`, `ROBOT_POSE`, `ANNOTATED_SLAM_MAP_IMAGE`, and
`FIND_ANYTHING`. The sweep captures RGB images before pose and object context
are gathered. When `/toLL` is available, the gatherer also georeferences
FindAnything map poses so the planner can compare the tree area with OSM paths.
The planner keeps map poses as tree destinations and can add an OSM-derived GPS
access leg when that geographic relation supports it. The tree executes the GPS
leg first when supplied, then navigates to the map-frame object locations. It
does not call FindAnything itself or convert geographic coordinates into map
coordinates by guesswork.

For `SATELLITE_MAP`, `context_gatherer` can dynamically choose an overview zoom
and optional detail maps without an LLM call. It derives mission extent from
GPS/request hints, deterministic mission-text keywords, and optional Overpass
features, then returns the primary overview through the existing `uri` fields and
all generated maps under `SATELLITE_MAP.map_artifacts`.

For `OSM_CONTEXT`, the gatherer uses the GPS fix or geographic hint as its
center and retrieves highway geometry, surfaces, access/barrier data, water
features, and relevant points through Overpass. Mission extent is dynamic:
roundtrip-like requests use at least 850 m and lake requests use at least
1200 m, overriding the 750 m general default. Lake-route results rank path-like,
unpaved, and water-adjacent linear features before truncating the payload to the
configured maximum, so source-order roads no longer displace useful gravel or
shore paths.

## Configuration and Observability

- BehaviorTree.ROS2 parameters configure the executor action name, tick frequency,
  Groot2 port, BT XML directories, plugin directories, and the default
  `FollowGPSWaypoints` action.
- `bt_executor` custom parameters configure plugin discovery, Nav2/service names,
  status topics, debug logging, and failure handling.
- `mission_coordinator` parameters configure the mission action, services,
  context gather action, BT executor action, timeouts, tree metadata file, demo
  mode, and known tree catalog.
- `llm_interface` parameters configure provider/model names, prompts, multimodal
  payload settings, and schema normalization.
- CLI and web UIs write JSONL transcripts under `~/.generalist_bt/chat_logs`.
- `context_gatherer` writes artifacts under `/tmp/context_gatherer` by default.
- The Husky navigation simulation can launch `navsat_transform_node` by default,
  exposing `/fromLL` for Nav2 geographic waypoint conversion. This interface is
  only meaningful when odometry, IMU, and GPS share a valid global reference.
- BehaviorTree.ROS2 creates a Groot2 publisher for each created tree on the
  configured port.
- `mission_reasoner` reads the static system description from
  `config/system_description.yaml` and can use
  `/llm_interface/extract_mission_requirements` as a semantic parser.

## Planned or Partially Implemented Extension Points

These are present as interfaces, metadata, or plan documents, but not as a
working runtime loop:

- Runtime BT regeneration after a failed execution.
- A `bt_updater` package that merges generated XML into canonical trees.
- Calling `PlanSubtree.srv` from `mission_coordinator`.
- Chaining multiple selected subtrees for one user mission.
- Executing newly generated XML without restarting or relaunching.
- MCP-backed tool traces for LLM planning and payload generation.
