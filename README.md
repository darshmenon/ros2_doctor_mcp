# ros2-doctor-mcp

[![CI](https://github.com/darshmenon/ros2_doctor_mcp/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/darshmenon/ros2_doctor_mcp/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/license-Apache--2.0-green)](LICENSE)

**Use it when** your ROS 2 robot isn't working and you want an AI assistant such as Claude or Cursor to find out why.

**What it does:** it is an MCP server (MCP is the plug-in interface assistants use to call tools). It runs the Nav2 (navigation), arm, SLAM (mapping) and camera checks and returns one list of problems. It is read-only: it sends nothing to the robot and changes nothing on it.

**What you get back:** findings, errors first. From a real `diagnose_robot` result on a simulated UR3 arm whose controller was switched off (`docs/demo_raw.txt`):

```
"summary": "2 error(s), 0 warning(s) across arm",
"findings": [
  {"level": "ERROR", "code": "CTRL_INACTIVE", "source": "arm", ...
  {"level": "ERROR", "code": "NO_ACTIVE_ARM_CTRL", "source": "arm", ...
```

**Try it with no robot and no ROS** (needs only `pip install`, see [Install](#install); it runs a bundled sample through the same code the tools use):

```
$ ros2-doctor-mcp --demo
Demo: sample output of the arm doctor, run through the same code a real diagnose_arm call uses.
ok: False   (2 error(s))

ERROR CTRL_INACTIVE   (raised by armdoc)
      what:  controller arm_controller (joint_trajectory_controller/JointTrajectoryController) is inactive, not active
      fix:   ros2 control set_controller_state arm_controller active
ERROR NO_ACTIVE_ARM_CTRL   (raised by armdoc)
      what:  no arm controller is active, so nothing can move the arm
      fix:   activate a joint trajectory controller, then run armdoc again
```

`ros2-doctor-mcp --status` lists which doctors are installed and exits 1 if one is missing.

**Why this and not `ros2 doctor` or `rqt`:** `ros2 doctor` checks your ROS install (versions, network setup) and `rqt` shows you graphs and plots to read yourself. This server asks the robot's own stack questions (is the controller active, is the transform fresh, is Nav2 progressing) and hands an AI assistant one ranked list of what is wrong, each with a next step. It is read-only and does not replace either tool for looking at a graph.

**First command,** after [installing from source](#install) (the [Docker](#install) route has its own command):

```bash
claude mcp add ros2-doctor -- ros2-doctor-mcp
```

Then ask: *"The robot on domain 77 won't move. Why?"* (the domain is your `ROS_DOMAIN_ID`). Other MCP clients: see [the JSON form](#use-with-claude-code).

![diagnose_robot on a UR3 with MoveIt: healthy, then the arm controller deactivated](docs/demo.gif)

*The tool results are real output captured through MCP on a UR3 + MoveIt Gazebo sim (healthy, then `arm_controller` deactivated). The question and the agent's reply are illustrative. Source: `docs/demo_raw.txt`, `docs/make_demo_gif.py`.*

![An agent calls ros2-doctor-mcp, which fans out to the read-only doctors](docs/architecture.png)

It wraps existing read-only doctors and returns one normalised result, `{ok, findings: [{level, code, msg, hint}]}`:

| Tool | Wraps | Answers |
|---|---|---|
| `diagnose_robot` | the four live doctors | **start here**: detects which stacks are on the domain (Nav2, an arm, MoveIt, SLAM, cameras), runs the Nav2, arm, SLAM and camera doctors that apply in parallel, returns one merged verdict, errors first, each finding tagged with its source |
| `diagnose_nav2` | [nav2_doctor](https://github.com/darshmenon/nav2_doctor) | stale TF, dead odom or scan, inactive Nav2 servers, no `cmd_vel`, flapping goals, no progress |
| `nav2_ready` | `nav2_doctor --ready` | pre-flight: can this stack navigate right now? |
| `diagnose_arm` | [armdoc](https://github.com/darshmenon/armdoc) | inactive controller, silent `/joint_states`, joint at a limit, stalled trajectory, missing `move_group` |
| `arm_ready` | `armdoc --ready` | pre-flight for a ros2_control arm |
| `diagnose_perception` | [percept_doctor](https://github.com/darshmenon/percept_doctor) | cameras, depth and point clouds: dead or stale streams, low rate, dark or frozen images, invalid depth, empty clouds, missing `camera_info` |
| `diagnose_slam` | [slam_doctor](https://github.com/darshmenon/slam_doctor) | SLAM health: map stalls and resets, lost tracking, large or frequent map corrections, odometry drift, silent odometry or scans (slam_toolbox, Cartographer, RTAB-Map, ORB-SLAM3) |
| `analyze_force` | [forcetrace](https://github.com/darshmenon/forcetrace) | offline: did a peg-in-hole or press run jam or insert, peak and steady force, time in contact |
| `check_reach` | [reachlens](https://github.com/darshmenon/reachlens) | offline: can a UR3 or UR5e reach this tool-down pose? IK error, manipulability, joint-limit margin |
| `score_map` | [nav_explore_eval](https://github.com/darshmenon/nav_explore_eval) | offline: coverage, wall recall and precision of a saved map against ground truth |
| `fleet_health` | [fleet_pulse](https://github.com/darshmenon/fleet_pulse) | offline: which robots in a fleet telemetry file are stuck, missing, slow, low on goals or on weak signal |
| `qos_lint` | [qos_lint](https://github.com/darshmenon/qos_lint) | publisher/subscriber pairs whose QoS can never connect (live graph or a saved dump) |
| `tf_audit` | [tf_audit](https://github.com/darshmenon/tf_audit) | stale transforms, two parents, loops, time jumps, disconnected frames (live or a saved dump) |
| `bag_diff` | [bag_diff](https://github.com/darshmenon/bag_diff) | offline: did a new rosbag2 recording regress against a known-good one |
| `hop_latency` | [hop_latency](https://github.com/darshmenon/hop_latency) | offline: which hop in a topic pipeline is slow, from a recording |
| `grasp_trial` | [graspdoc](https://github.com/darshmenon/graspdoc) | offline: why a pick-and-place trial failed, or whether a reported success was real, judged by true object pose |
| `mjcf_lint` | [mjcf_doctor](https://github.com/darshmenon/mjcf_doctor) | offline: is a MuJoCo model (timestep, mass, friction, tipping, joint ranges) the reason a grasp result looks wrong |
| `ros_deps` | [ros_deps_doctor](https://github.com/darshmenon/ros_deps_doctor) | offline: ROS 2 packages using dependencies their package.xml does not declare |
| `slam_score` | [slam_score](https://github.com/darshmenon/slam_score) | offline: does a recorded SLAM map match the true walls (wall match, ghost walls, map-to-odom gap) |
| `imu_check` | [lidar_imu_check](https://github.com/darshmenon/lidar_imu_check) | offline: is an IMU in a rosbag2 trustworthy (lag, scale, bias, yaw offset, gravity) |
| `vslam_preflight` | [vslam_preflight](https://github.com/darshmenon/vslam_preflight) | offline: visual SLAM settings vs the recorded camera, or tracking-loss count in a log |
| `probe_check` | [run_hygiene](https://github.com/darshmenon/run_hygiene) | offline: did the measuring probe freeze while the reference moved |
| `launch_order` | [launch_order](https://github.com/darshmenon/launch_order) | offline: nodes that start before what they depend on (launch file or log) |
| `wait_graph` | [wait_graph](https://github.com/darshmenon/wait_graph) | offline: deadlock cycles among grid robots, and who holds up whom |
| `energy_pibt` | [energy_pibt](https://github.com/darshmenon/energy_pibt) | simulation: do batteries last for a warehouse fleet of this size with 3 or 5 chargers |
| `doctor_status` | PATH and installed modules | which live doctors (nav2, arm, slam, perception) and offline tools can run on this machine right now; call it when a diagnose tool reports a missing command |
| `ros_graph` | `ros2 node list`, `ros2 topic list -t` | what is visible on a domain; start here when a doctor says nothing is visible |
| `learn_baseline`, `list_baselines` | the doctors' `--learn` | record what normal looks like for this robot (message rates) while it is healthy; then pass `baseline=<name>` to any `diagnose_*` tool to be warned with `RATE_DROP` / `RATE_SPIKE` when a stream drifts. Writes one small file in `~/.ros2_doctor/baselines` (override with `ROS2_DOCTOR_BASELINE_DIR`), nothing on the robot |
| `explain_code` | every doctor's hint table | offline, instant: what a finding code (`CMD_ZERO`, `TF_FREEZE`, `RATE_DROP` ...) means, which doctor raises it, and the next step; unknown codes return the closest known ones |
| `analyze_trajectory` | [trajlens](https://github.com/darshmenon/trajlens) | offline: jerk spikes, limit violations, slow profiles in a recorded trajectory (CSV, JSON, rosbag2); no robot needed |

The server also offers a resource, `doctor://codes` (the full finding-code catalog), and a prompt, `why_isnt_my_robot_moving`, that walks an agent through diagnose, explain and propose. The catalog is generated from the doctors' hint tables with `scripts/build_catalog.py`; a test fails when a doctor adds a code the catalog lacks.

Every diagnose tool takes `ns` (namespace), `seconds` (watch time, clamped to 1 to 120) and `domain_id` (sets `ROS_DOMAIN_ID` for that call only). Each finding carries a `hint` with a suggested next step.

## What it has found

![Findings from live Gazebo runs and from testing](docs/findings.png)

Every row except `by design` comes from a run on a UR3 + MoveIt or Nav2 Gazebo sim, or from a bug the testing caught. Nothing here was run on real hardware.

## Install

**Docker** (nothing else to install for the live checks). The image holds ROS 2 Humble and four doctors: nav2_doctor, armdoc, slam_doctor and percept_doctor. The offline tools behind `analyze_force`, `check_reach`, `score_map` and `analyze_trajectory` are **not** included, so those four tools return an error there.

```bash
docker build -t ros2-doctor-mcp https://github.com/darshmenon/ros2_doctor_mcp.git
claude mcp add ros2-doctor -- docker run -i --rm --net=host -e ROS_DOMAIN_ID=0 ros2-doctor-mcp
```

`--net=host` lets the container see robots on this machine; set `ROS_DOMAIN_ID` to match yours (or pass `domain_id` in a tool call). The image uses UDP-only Fast DDS, because shared memory does not work between a container and the host (discovery succeeds but no data arrives).

**From source** (you already have ROS 2; Python 3.10 or newer):

```bash
source /opt/ros/humble/setup.bash               # use your distro
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
for r in nav2_doctor armdoc slam_doctor percept_doctor; do git clone https://github.com/darshmenon/$r.git; done
cd .. && colcon build --packages-select nav2_doctor armdoc slam_doctor percept_doctor && source install/setup.bash

/usr/bin/python3 -m venv --system-site-packages ~/doctor-venv && source ~/doctor-venv/bin/activate   # the Python your ROS uses
pip install ros2-doctor-mcp      # latest main instead: pip install git+https://github.com/darshmenon/ros2_doctor_mcp.git
```

For the offline tools, install these into the same environment:

```bash
pip install nav_explore_eval \
    git+https://github.com/darshmenon/forcetrace \
    git+https://github.com/darshmenon/reachlens \
    git+https://github.com/darshmenon/trajlens      # the PyPI package named trajlens is an unrelated project
```

`check_reach` also needs an arm model file, see [reachlens: Models](https://github.com/darshmenon/reachlens#models).

Run the server from a shell where ROS 2, your workspace and the virtual environment are active.

## Optional tools

`fleet_health`, `qos_lint`, `tf_audit`, `bag_diff`, `hop_latency`, `launch_order`, `wait_graph`, `energy_pibt`, `grasp_trial`, `mjcf_lint`, `ros_deps`, `slam_score`, `imu_check`, `vslam_preflight` and `probe_check` each call a small standalone tool. The server installs and runs without them; a tool whose package is absent returns an install hint. They have no pip packages, so clone the ones you want and put the clones on `PYTHONPATH`:

```bash
for r in fleet_pulse qos_lint tf_audit bag_diff hop_latency launch_order wait_graph energy_pibt; do git clone https://github.com/darshmenon/$r ~/$r; done
claude mcp add ros2-doctor -e PYTHONPATH="$HOME/fleet_pulse:$HOME/qos_lint:$HOME/tf_audit:$HOME/bag_diff:$HOME/hop_latency:$HOME/launch_order:$HOME/wait_graph:$HOME/energy_pibt:$PYTHONPATH" -- ros2-doctor-mcp
```

`qos_lint` and `tf_audit` can read a running system; `energy_pibt` runs a simulation and the rest read files only. `hop_latency` analyses a recording made with that repo's `recorder.py`. None of them are in the Docker image.

Credits: wraps [fleet_pulse](https://github.com/darshmenon/fleet_pulse), [qos_lint](https://github.com/darshmenon/qos_lint), [tf_audit](https://github.com/darshmenon/tf_audit), [bag_diff](https://github.com/darshmenon/bag_diff), [hop_latency](https://github.com/darshmenon/hop_latency), [launch_order](https://github.com/darshmenon/launch_order), [wait_graph](https://github.com/darshmenon/wait_graph) and [energy_pibt](https://github.com/darshmenon/energy_pibt).

## Use with Claude Code

```bash
claude mcp add ros2-doctor -- ros2-doctor-mcp
```

or in `.mcp.json`:

```json
{"mcpServers": {"ros2-doctor": {"command": "ros2-doctor-mcp"}}}
```

Then ask: *"The robot on domain 77 won't move. Why?"* and the agent calls `diagnose_robot`.

## Configuration

The four live doctors are found on `PATH`, else through `ros2 run`; the offline tools on `PATH`, else with `python3 -m`. Override any of them with an environment variable (`ROS2_DOCTOR_NAV2_CMD`, `_ARM_CMD`, `_SLAM_CMD`, `_PERCEPTION_CMD`, `_TRAJLENS_CMD`, `_FORCETRACE_CMD`, `_REACHLENS_CMD`, `_NAVEVAL_CMD`), for example:

```bash
ROS2_DOCTOR_NAV2_CMD="python3 -m nav2_doctor.doctor"
ROS2_DOCTOR_ARM_CMD="ros2 run armdoc armdoc"
```

## Not included

`nav2_fault_inject` and `armchaos` deliberately break a running robot, so they stay out of a read-only server. `ctrlbench` is a long benchmark, not a quick question.

## How it differs from other ROS 2 MCP servers

Most open ROS MCP servers expose the graph (nodes, topics, services, parameters, transforms) and many can also publish or call services, sometimes behind a read-only switch. This one has no write path at all, and instead of raw introspection it returns diagnosis findings (codes with a plain explanation) from the doctors. A test checks the package source for publishers, service clients and goal senders.

## Safety

- The wrapped doctors only subscribe to topics and query lifecycle or controller state.
- The server runs them as subprocesses with a hard timeout and a clamped watch time. There is no tool that publishes, calls a mutating service, or sends a goal.
- Pairs well with a control-oriented ROS MCP server: let that one move the robot, and use this one to find out why it did not.

## Scoreboard

[docs/scoreboard.md](docs/scoreboard.md): 23 injected faults across nav2_doctor, armdoc and percept_doctor, each with the finding code fixed in advance, plus 5 healthy controls. All 23 were named by the doctor that owns them and all 5 controls stayed free of errors and warnings. The graphs are the synthetic fakes from each doctor's integration tests, so this is a regression table for the rules on the fault patterns they model, not recall on a real robot (those faults were chosen with the rules in hand). A few scenarios also raise a second, related code (a wrong namespace cascades into `ODOM_NONE`, `SCAN_NONE`, `NODE_MISSING`); the table lists everything reported. Re-run it with `python3 scripts/scoreboard.py` in a sourced ROS 2 shell with the doctors cloned next to each other.

## Tests

```bash
pip install ".[test]" && pytest -q
```

The unit tests stub the subprocess, so they need neither ROS nor a robot. The Nav2 and arm tools were also run end to end through the MCP protocol against live Gazebo sims (see the changelog).

## Roadmap

- fault injectors (nav2_fault_inject, armchaos) are deliberately not exposed: this server stays read-only
- merged node logs tied to a finding
- multi-robot: one call per namespace

## Tested on

- 2026-12-18: `python3 -m pytest -q` on Python 3.10.12 with ROS 2 Humble sourced: 36 passed, 1 skipped. The tests stub the subprocess; no robot, simulator or live ROS graph was used.

License: Apache-2.0.

## Works well with

| Repo | How |
|---|---|
| [nav2_doctor](https://github.com/darshmenon/nav2_doctor) | tool it calls |
| [armdoc](https://github.com/darshmenon/armdoc) | tool it calls |
| [slam_doctor](https://github.com/darshmenon/slam_doctor) | tool it calls |
| [percept_doctor](https://github.com/darshmenon/percept_doctor) | tool it calls |
| [ros2-doctor-tools](https://github.com/darshmenon/ros2-doctor-tools) | index of the tools |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
