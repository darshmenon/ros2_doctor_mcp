# Changelog

## 0.2.0
- New offline tools: `grasp_trial`, `mjcf_lint`, `ros_deps`, `slam_score`, `imu_check`, `vslam_preflight` and `probe_check`, each wrapping an optional standalone tool.
- `ros2-doctor-mcp --demo` prints a sample diagnosis with no robot, no ROS and no doctor installed; `--status` lists which doctors are installed (exit 1 if one is missing). The missing-doctor and no-JSON errors now say what to do next. README: a no-robot example with its output and a line on how this differs from `ros2 doctor` and `rqt`.
- New tool `doctor_status`: which live doctors (nav2, arm, slam, perception) and offline tools can run on this machine, from PATH, env overrides and installed modules. A test pins that every live doctor has its own diagnose tool.
- New optional tools `wait_graph` (deadlocks in grid-robot telemetry) and `energy_pibt` (battery simulation for a warehouse fleet).
- New tools `fleet_health`, `qos_lint`, `tf_audit`, `bag_diff`, `hop_latency` and `launch_order`, each wrapping an optional standalone tool; without its clone on `PYTHONPATH` a tool returns an install hint.
- Every tool now carries MCP annotations (`readOnlyHint`, `destructiveHint: false`); `learn_baseline` is marked as writing one local file. New tests fail if the package source gains a publisher, service client, parameter write or goal sender, or if a tool lacks the annotations or a README entry.
- New `--transport streamable-http|sse` with `--host` (default 127.0.0.1) and `--port` (default 8000) for remote robots such as a Jetson without Docker stdio. No authentication: keep it on localhost or behind a tunnel. Initialize returns HTTP 200 on mcp 2.3.0 and 1.29.0.
- Works with mcp 2.x: the server imports `MCPServer` (renamed from `FastMCP`) and falls back to `FastMCP` on 1.x; the `<2` pin is gone. Checked on mcp 2.3.0 and 1.29.0: 15 tools, 1 prompt, 1 resource on both.
- Fixed: the errors for a missing trajlens, forcetrace or reachlens told users to install them from PyPI by name. They now give the GitHub install (`pip install git+https://github.com/darshmenon/<name>`).
- Fixed: the `diagnose_slam` description promised a missing-loop-closure finding that slam_doctor does not have; it now lists what slam_doctor reports.
- The package description now names everything covered, not only Nav2 and arms.

## 0.1.1
- First release on PyPI.
- `scripts/scoreboard.py` injects 23 faults into the fake Nav2, arm and camera graphs and records whether the owning doctor names each; 5 healthy controls must stay clean. Result: 23 of 23 named, 5 of 5 controls clean (`docs/scoreboard.md`, `.json`). Synthetic graphs, so a regression table rather than real-robot recall.
- Per-robot baselines through MCP: new `learn_baseline` and `list_baselines` tools, and a `baseline` argument on `diagnose_robot`, `diagnose_nav2`, `diagnose_arm`, `diagnose_slam` and `diagnose_perception`. The baseline name is a label, never a path (1 to 40 letters, digits, `_`, `-`); files live in `~/.ros2_doctor/baselines`. `diagnose_robot` applies a baseline only to the doctors that have one and reports which. Run through MCP stdio against the fake arm: learned 50 Hz, then `diagnose_arm` returned `RATE_DROP` at 10 Hz. Needs doctors with `--learn` (nav2_doctor, armdoc, slam_doctor, percept_doctor from this release on). Tool count is now 15.
- New `explain_code` tool (what a finding code from any doctor means and the next step; unknown codes return the closest ones), a `doctor://codes` resource with the full catalog (78 codes, generated from the doctors' hint tables by `scripts/build_catalog.py`), and a `why_isnt_my_robot_moving` prompt. A test fails when a doctor adds a code the catalog lacks. Tool count is now 13.

## 0.1.0
- New `diagnose_perception` (percept_doctor); `diagnose_robot` now also detects camera and point cloud topics. Run through the Docker image over MCP against a dark fake camera on the host: `IMAGE_DARK` with its hint. The tool count is now 12.
- Docker image (ROS 2 Humble, nav2_doctor, armdoc, slam_doctor built in). Tested end to end over MCP stdio against a fake arm + MoveIt on the host: reads healthy. Needed a UDP-only Fast DDS profile (baked in): with the default shared memory the container discovered the robot but received no data.
- Fix: depend on `mcp>=1.2,<2`. mcp 2.x renamed `FastMCP`, so a fresh `pip install` pulled a version the server could not import. Found by the Docker build; a test now imports the server and checks all 11 tools register.
- Fix: the Docker image upgrades pip and setuptools first; the stock ones installed an empty `UNKNOWN` package from `pyproject.toml`.
- Fix: `diagnose_robot` also detects an arm from the `controller_manager/list_controllers` service, not only a node named `controller_manager`. `ros_graph` now lists services.
- Demo GIF (real `diagnose_robot` results from a UR3 + MoveIt sim). Release workflow with a PyPI job that stays skipped until the repository variable `PUBLISH_PYPI` is `true`. The package builds and passes `twine check`.
- New `diagnose_robot`: lists the graph, detects Nav2, ros2_control arm, MoveIt and SLAM, runs each applicable doctor in parallel and merges the findings (errors first, tagged by source). Run through MCP on a live UR3 + MoveIt Gazebo sim: healthy reads healthy (stacks arm, moveit); with the arm controller deactivated it returns `CTRL_INACTIVE` and `NO_ACTIVE_ARM_CTRL`. Only the arm path was run live; the Nav2 and SLAM branches of the combined tool are unit-tested.
- Live check of `--moveit` on that sim: `MOVEIT_CTRL_MISMATCH` fired for a wrong controller name set on move_group and cleared when restored.
- New `check_reach` (reachlens; run through MCP on a UR3 pose) and `score_map` (nav_explore_eval; run through MCP on a map scored against itself, 100% as expected).
- New `diagnose_slam` (slam_doctor) and `analyze_force` (forcetrace; `analyze_force` run through MCP on a bundled Gazebo UR3 peg run). Findings are sorted errors first.
- `diagnose_arm` and `arm_ready` run through MCP on a live UR3 Gazebo sim: healthy reads healthy (no false positives); with the arm controller deactivated they return `CTRL_INACTIVE` and `NO_ACTIVE_ARM_CTRL`. That run exposed a noise bug in armdoc, now fixed there.
- New `ros_graph` (nodes and topics on a domain) and `analyze_trajectory` (offline trajlens check). `analyze_trajectory` was run through MCP on the bundled UR3 jerky example; `ros_graph` through MCP on an empty domain.

- First version: `diagnose_nav2`, `nav2_ready`, `diagnose_arm`, `arm_ready`, wrapping nav2_doctor and armdoc (read-only), with one normalised result shape and per-call `domain_id`.
- Tested end to end through the MCP stdio protocol against a live rosnav Gazebo sim whose Nav2 never came up (no `base_link` to `odom` transform): `diagnose_nav2` returned `TF_NONE`, `ODOM_NONE` and `SCAN_NONE` with hints. The arm tools are covered by unit tests with a stubbed subprocess only; not yet run live through MCP.
