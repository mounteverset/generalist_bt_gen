# generalist_bt_gen

This repository contains a ROS 2 stack that validates a natural-language mission,
selects a known behavior tree, gathers the tree's required context, generates a
blackboard payload, and executes the tree on an autonomous mobile robot.
Runtime tree regeneration remains a planned extension; the current mission path
selects from the configured catalogue.

The general idea is to have a given set of BT skills that call ROS 2 services/actions, while a **mission coordinator** node outside the tree first asks `mission_reasoner` whether the mission is compatible with the robot capabilities. The reasoner can ask `llm_interface` to extract structured mission requirements, but the final capability decision remains deterministic. After that gate, the coordinator talks to the LLM to decide **which** subtree/entry point should run next. The BT itself remains a pure execution layer.

The way to interact with the system is by chat, either via CLI or via a simple web interface; both talk to the mission coordinator action server.

All current "thinking" (LLM calls, mission validation, selection, and payload
generation) happens **outside** the BT. The coordinator gathers context
(cameras, GPS, OpenStreetMap geometry, satellite maps, and FindAnything object
locations) via `context_gatherer`,
queries LangChain, and then instructs `bt_executor` which subtree to execute.
Blackboard updates produced by the LLM are injected before the BT run; no
dedicated LLM plugins live inside the tree.

## Tree catalogue and route coordinates

The current mission-selectable catalogue is:

| Tree | Route coordinates | Purpose |
| --- | --- | --- |
| `temperature_logging.xml` | Map-frame `waypoints` (`x,y,yaw`) | Navigate and log temperature |
| `gps_waypoint_navigation.xml` | Geographic `gps_waypoints` (`lat,lon[,yaw]`) | Follow a GPS/OSM route |
| `gps_temperature_logging.xml` | Geographic `gps_waypoints` | Follow a GPS route and log temperature |
| `blueboat_temperature_logging.xml` | Geographic WGS84 `gps_waypoints` | BlueBoat only: sail to stations, lower the probe, and log water temperature (filtered out by `mission_reasoner` for the Husky system description) |
| `navigate_and_photograph.xml` | Geographic `gps_waypoints` | Navigate and photograph by distance |
| `find_and_drive_to_nearest_object.xml` | FindAnything map-frame `waypoints` plus optional OSM `gps_waypoints` | Follow a GPS access leg, then visit object locations |
| `explore_area.xml` | Geographic `gps_waypoints` plus optional area overlays | Explore an area using OSM/satellite context and Nav2 GPS waypoint following |

`360_rgb_sweep.xml` is bundled as an internal active-context routine, not a
mission-selection candidate. Geographic routes deliberately use a separate
payload key and `MoveToGPS` action node so latitude/longitude is not interpreted
as map-frame meters by `MoveTo`.

## Installation

### Prerequisites

- **OS**: Ubuntu 24.04 LTS (or compatible)
- **ROS 2**: Jazzy Jalisco
- **Python**: 3.12+

### 1. Install ROS 2 Jazzy

Follow the official ROS 2 Jazzy installation guide: https://docs.ros.org/en/jazzy/Installation.html

```bash
# After installing ROS 2, source it
source /opt/ros/jazzy/setup.bash
```

### 2. Clone the Repository

```bash
git clone <repository-url>
cd generalist_bt_gen
```

### 3. Install Python Dependencies

The project requires several Python packages that are not part of the standard ROS 2 installation:

```bash
# Install Python dependencies for the LLM interface and web UI
pip3 install fastapi uvicorn jinja2 rich langchain langchain-core langchain-google-genai --break-system-packages
```

**Installed packages:**
- `fastapi` (0.129.0+) - Web framework for the browser UI
- `uvicorn` (0.40.0+) - ASGI server for FastAPI
- `jinja2` - Template engine for HTML rendering
- `rich` - Terminal formatting for CLI chat
- `langchain` (1.2.10+) - LLM orchestration framework
- `langchain-core` (1.2.13+) - Core LangChain components
- `langchain-google-genai` (4.2.0+) - Google Gemini integration

> **Note**: On Ubuntu 24.04 and later, pip requires `--break-system-packages` flag when installing outside a virtual environment. ROS 2 Jazzy on Ubuntu 24.04 uses the system Python.

### 4. Build the Workspace

```bash
# Initialize rosdep (if not already done)
sudo rosdep init
rosdep update

# Install ROS 2 package dependencies
rosdep install --from-paths src --ignore-src -y

# Build all packages
source /opt/ros/jazzy/setup.bash
colcon build
```

### 5. Source the Workspace

```bash
source install/setup.bash
```

### 6. Verify Installation

Test that the Python nodes can be found:

```bash
# Check if ROS 2 nodes are available
ros2 pkg list | grep -E "(user_interface|llm_interface|mission_coordinator|bt_executor)"

# Test Python imports
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 -c "import fastapi; import langchain; from langchain_google_genai import ChatGoogleGenerativeAI; print('✅ All dependencies OK')"
```

## Docker

The Docker image contains two ROS 2 overlays, built in dependency order:

1. `/opt/ws/okvis_ws` contains OKVIS2-X, FindAnything, and the language feature packages from `../okvis_ws/src`.
2. `/opt/ws/generalist_bt_gen` contains this workspace and is built on top of the OKVIS overlay.

Build and start the base development container:

```bash
docker compose build workspace
docker compose up -d workspace
docker compose exec workspace bash
```

Forward only the API keys required by a shell instead of storing them in Compose:

```bash
docker compose exec -e OPENAI_API_KEY -e OPENROUTER_API_KEY -e GOOGLE_API_KEY workspace bash
```

The image is CUDA-enabled and defaults to CUDA compute capability `8.6`. Override the build settings when needed:

```bash
CUDA_ARCHITECTURES=89 BUILD_JOBS=8 docker compose build workspace
```

The base Compose file intentionally does not require attached hardware. When an NVIDIA GPU and RealSense camera are available, enable the hardware override. This requires a working host NVIDIA driver, NVIDIA Container Toolkit, and an attached camera that provides `/dev/bus/usb`:

```bash
xhost +si:localuser:root
docker compose -f compose.yaml -f compose.hardware.yaml up -d workspace
```

Open separate shells with `docker compose exec workspace bash` to launch OKVIS and the generalist stack. The entrypoint automatically sources ROS 2 Jazzy, then `okvis_ws`, then `generalist_bt_gen`. Host networking lets the container join the same ROS domain as the Husky; set `ROS_DOMAIN_ID` in the shell that invokes Compose if the robot uses a nonzero domain.

API keys forwarded with `docker compose exec -e` exist only in that process; they are not copied into the image or stored in Compose. Rebuild the image after source changes because both workspaces are copied into it. Existing `build`, `install`, `log`, bag files, and Git metadata are excluded.

## Simulation Setup (Clearpath Husky A200)

For testing behavior trees without physical hardware, use the Clearpath Husky A200 simulation with Gazebo Harmonic.

`clearpath_a200_navigation_sim.launch.py` starts the mock GPS publisher and
enables `navsat_transform_node` by default. This exposes `/fromLL` for Nav2
`FollowGPSWaypoints`; it does not make the solar-farm world geographically match
an external OSM route.

### Install Husky Simulation

```bash
# Install from apt (recommended)
sudo apt-get update
sudo apt-get install ros-jazzy-clearpath-simulator

# Or source install (see docs/husky_simulation_setup.md)
```

### Launch with tmux (Multi-Panel)

We provide a tmux script to manage multiple ROS nodes simultaneously:

```bash
# Launch all nodes in separate tmux panes
./scripts/tmux_ros_launch.sh

# Then attach to the session
./scripts/tmux_ros_launch.sh attach

# When done: ./scripts/tmux_ros_launch.sh kill
```

This creates a session with 5 windows:
- **sim** - Husky simulation (Gazebo Harmonic)
- **bt_stack** - Behavior tree executor + coordinator
- **web_ui** - Web UI monitor
- **teleop** - Keyboard control
- **logs** - ROS topic/node inspection

Learn more: [Using tmux with ROS](./docs/tmux_ros_guide.md)

## Dependencies / Tech stack

- BehaviorTree.CPP as Behavior Tree framework
- ROS 2 Jazzy
- BehaviorTree.ROS2 as behavior tree wrapper
- **Gazebo Harmonic** - 3D simulator (via ros-jazzy-ros-gz)
- **Clearpath Husky A200** - Simulated robot platform
- LangChain for requirement extraction, tree selection, and payload generation
- OpenAI, Gemini, or OpenRouter API providers
- MapTiler for annotated map imagery
- OpenStreetMap Overpass API for route geometry, surfaces, access, barriers, and
  water features

## Repo structure

- project_roadmap.md -> currently working on v0.5
- bt_executor -> extends BehaviorTree.ROS2 with needed functionality
- robot_actions -> robot-specific BT actions such as `MoveTo`, `MoveToGPS`,
  `TakePhoto`, and the waypoint parsers
- mission_coordinator -> orchestrates LLM planning + bt_executor goals
- mission_reasoner -> checks natural-language missions against robot capabilities before BT selection
- llm_interface -> LangChain-backed requirement extraction, tree selection, and
  payload generation
- context_gatherer -> ROS sensor, satellite-map, and OpenStreetMap context

For the complete handoff from implemented BT.CPP robot action plugins to a
running mission, see
[From BT.CPP Robot Action Plugins to a Running Mission](./docs/robot_action_plugins_to_running_system.md).

### Possible scenarios where this approach can outperform current methods of behavior tree generation and hence show higher levels of deliberation for the robot:

- Give commands like
  - "Drive around the lake and take photos every 10m" - unclear without context which lake
  - "Explore this field and take pictures of all solitary standing trees." - unclear which field, how to explore, finding solitary trees
  - "Cover the whole field and search for a lost key" - coverage path planning, search mission
- Situation specific recoveries like a stuck robot - can't proceed to drive with current plan, trying to find an alternative path with visual context of sorrounding and satellite map
- Can give always suggestions or even create additions to the skill catalogue of composable bt actions
