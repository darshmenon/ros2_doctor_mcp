"""MCP server: ask 'why isn't my robot moving?' and get a diagnosis. Read-only, never publishes."""
try:  # mcp 2.x renamed FastMCP to MCPServer; the decorator API is unchanged
    from mcp.server import MCPServer as FastMCP
except ImportError:  # mcp 1.x
    from mcp.server.fastmcp import FastMCP

from mcp.types import ToolAnnotations

from . import core, extras

# every tool only reads the robot graph or files; learn_baseline also writes one local baseline file
READ_ONLY = ToolAnnotations(readOnlyHint=True, destructiveHint=False, openWorldHint=False)
WRITES_LOCAL_FILE = ToolAnnotations(readOnlyHint=False, destructiveHint=False, openWorldHint=False)

mcp = FastMCP("ros2-doctor")


@mcp.tool(annotations=READ_ONLY)
def diagnose_robot(ns: str = "", seconds: float = 8.0, domain_id: int | None = None, baseline: str | None = None) -> dict:
    """Start here. Looks at the ROS graph, detects which stacks are present (Nav2, a ros2_control or MoveIt
    arm, SLAM, cameras), runs every doctor that applies in parallel and returns one merged verdict, errors first, each
    finding tagged with its source. Good for mobile manipulators. Read-only. baseline names a set recorded with
    learn_baseline: each doctor that has one also flags streams far slower or faster than this robot's normal."""
    return core.diagnose_all(ns=ns, seconds=seconds, domain_id=domain_id, baseline=baseline)


@mcp.tool(annotations=READ_ONLY)
def diagnose_nav2(ns: str = "", seconds: float = 8.0, domain_id: int | None = None, baseline: str | None = None) -> dict:
    """Watch a running Nav2 stack and name why the robot is not moving (stale TF, dead odom/scan,
    inactive lifecycle nodes, no cmd_vel, flapping goals ...). Read-only. Returns ok and findings with hints."""
    return core.run("nav2", ns=ns, seconds=seconds, domain_id=domain_id, baseline=baseline)


@mcp.tool(annotations=READ_ONLY)
def nav2_ready(ns: str = "", seconds: float = 10.0, domain_id: int | None = None) -> dict:
    """Pre-flight check for Nav2: ok is true only if every server is active and the streams are alive."""
    return core.run("nav2", ns=ns, seconds=seconds, ready=True, domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def diagnose_arm(ns: str = "", moveit: bool = False, seconds: float = 8.0, domain_id: int | None = None,
                 baseline: str | None = None) -> dict:
    """Watch a ros2_control / MoveIt 2 arm and name why it is not moving (inactive controller, silent
    joint_states, joint at a limit, stalled trajectory, missing move_group ...). Read-only."""
    return core.run("arm", ns=ns, moveit=moveit, seconds=seconds, domain_id=domain_id, baseline=baseline)


@mcp.tool(annotations=READ_ONLY)
def arm_ready(ns: str = "", moveit: bool = False, seconds: float = 10.0, domain_id: int | None = None) -> dict:
    """Pre-flight check for a ros2_control arm: ok only if it can move now."""
    return core.run("arm", ns=ns, moveit=moveit, seconds=seconds, ready=True, domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def diagnose_slam(ns: str = "", seconds: float = 8.0, domain_id: int | None = None, baseline: str | None = None) -> dict:
    """Watch a running SLAM (slam_toolbox, Cartographer, RTAB-Map, ORB-SLAM3) and report a missing map or
    map->odom, lost or flapping tracking, map stalls and resets, large or bursty map corrections, odometry drift and
    silent odometry or laser scans. Read-only. Uses slam_doctor."""
    return core.run("slam", ns=ns, seconds=seconds, domain_id=domain_id, baseline=baseline)


@mcp.tool(annotations=READ_ONLY)
def diagnose_perception(ns: str = "", seconds: float = 8.0, domain_id: int | None = None, baseline: str | None = None) -> dict:
    """Watch the cameras, depth sensors and point clouds on a running robot and report a dead or stale stream,
    low rate, dark, blown-out or frozen images, mostly invalid depth, empty clouds and missing camera_info.
    Read-only. Uses percept_doctor."""
    return core.run("perception", ns=ns, seconds=seconds, domain_id=domain_id, baseline=baseline)


@mcp.tool(annotations=READ_ONLY)
def analyze_force(path: str, cols: str | None = None) -> dict:
    """Offline verdict on a recorded contact-force run (peg-in-hole, press, push; CSV): jammed or not, inserted
    or not, peak and steady force, time in contact. Needs no robot. cols maps CSV columns, e.g. t=time,f_axial=Fz."""
    return core.analyze_force(path, cols=cols)


@mcp.tool(annotations=READ_ONLY)
def check_reach(x: float, y: float, z: float, arm: str = "ur3", tool_length: float = 0.0) -> dict:
    """Can a UR arm (ur3 or ur5e) reach a tool-down pose at x, y, z metres in the base frame? Returns reachable,
    the IK error, manipulability and joint-limit margin. Offline, no robot needed (MuJoCo IK via reachlens)."""
    return core.check_reach(x, y, z, arm=arm, tool_length=tool_length)


@mcp.tool(annotations=READ_ONLY)
def score_map(map_yaml: str, truth_yaml: str, align: bool = False) -> dict:
    """Score a saved occupancy map (map_saver .yaml) against a ground-truth map: coverage, wall recall and
    precision, false-free area. align=true searches for the best translation first. Offline (nav_explore_eval)."""
    return core.score_map(map_yaml, truth_yaml, align=align)


@mcp.tool(annotations=READ_ONLY)
def fleet_health(path: str) -> dict:
    """Offline: which robots in a fleet are outliers? Reads a JSON-lines telemetry file and flags robots that are
    stuck, missing, slow, reaching few goals or on weak signal. Uses fleet_pulse (optional)."""
    return extras.fleet_health(path)


@mcp.tool(annotations=READ_ONLY)
def qos_lint(path: str = "", topics: list[str] | None = None, domain_id: int | None = None) -> dict:
    """Why does a subscriber get nothing although the publisher is running? Finds publisher/subscriber pairs with
    incompatible QoS. With no path it scans the running graph (topics limits the scan); path reads a saved
    `ros2 topic info -v` dump instead. Read-only. Uses qos_lint (optional)."""
    return extras.qos_lint(path=path, topics=topics, domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def tf_audit(dump: str = "", base: str = "base_link", root: str | None = None, max_age: float = 1.0,
             duration: float = 5.0, use_sim_time: bool = False, domain_id: int | None = None) -> dict:
    """Find TF tree problems: stale transforms, two parents, loops, time jumps, frames not connected to base. With no
    dump it listens to /tf and /tf_static for `duration` seconds; dump reads a saved tf_audit JSON. Read-only.
    Uses tf_audit (optional)."""
    return extras.tf_audit(dump=dump, base=base, root=root, max_age=max_age, duration=duration,
                           use_sim_time=use_sim_time, domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def bag_diff(baseline: str, candidate: str, ignore: str | None = None, rate_tol: float = 0.1,
             count_tol: float = 0.1) -> dict:
    """Offline regression check of a new rosbag2 recording against a known-good one (db3 or MCAP): missing topics,
    count and rate changes, long gaps, TF jumps. ignore is a regex of topics to skip. Uses bag_diff (optional)."""
    return extras.bag_diff(baseline, candidate, ignore=ignore, rate_tol=rate_tol, count_tol=count_tol)


@mcp.tool(annotations=READ_ONLY)
def hop_latency(path: str, chain: list[str]) -> dict:
    """Offline: which stage of a topic pipeline is slow? Reads a hop_latency JSON-lines recording; chain lists the
    topics from first to last. Returns per-hop and end-to-end latency. Uses hop_latency (optional)."""
    return extras.hop_latency(path, chain)


@mcp.tool(annotations=READ_ONLY)
def launch_order(path: str, deps: str) -> dict:
    """Offline: do nodes start before what they depend on? path is a .py launch file (read, never executed) or a
    saved launch log; deps is a JSON file listing each node's needs. Uses launch_order (optional)."""
    return extras.launch_order(path, deps)


@mcp.tool(annotations=READ_ONLY)
def wait_graph(path: str, map_path: str = "", t: int | None = None) -> dict:
    """Offline: why are grid robots stuck? From JSON-lines telemetry, finds deadlock cycles and which robots hold up
    which. map_path is an optional MAPF .map file; t picks a frame (default: first deadlock, else last).
    Uses wait_graph (optional)."""
    return extras.wait_graph(path, map_path=map_path, t=t)


@mcp.tool(annotations=READ_ONLY)
def energy_pibt(robots: int = 6, chargers: int = 3, seeds: int = 3, ticks: int = 400) -> dict:
    """Offline simulation: will a warehouse fleet of this size keep its batteries up with 3 or 5 chargers? Compares
    no charging, a battery threshold and energy-aware planning on a fixed map. Uses energy_pibt (optional)."""
    return extras.energy_pibt(robots=robots, chargers=chargers, seeds=seeds, ticks=ticks)


@mcp.tool(annotations=READ_ONLY)
def ros_graph(domain_id: int | None = None) -> dict:
    """List the nodes and topics visible on a ROS domain (read-only). Use it first when a doctor reports
    that nothing is visible, to find the right domain or namespace."""
    return core.graph(domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def analyze_trajectory(path: str, urdf: str | None = None, rate: float | None = None) -> dict:
    """Offline quality check of a recorded joint trajectory (CSV, JSON or rosbag2) with trajlens: jerk spikes,
    limit violations, slow profiles, gaps. Needs no running robot. urdf adds joint limits."""
    return core.analyze_trajectory(path, urdf=urdf, rate=rate)


@mcp.tool(annotations=WRITES_LOCAL_FILE)
def learn_baseline(kind: str, name: str = "default", ns: str = "", seconds: float = 30.0, domain_id: int | None = None) -> dict:
    """Record what normal looks like for THIS robot: watch it for `seconds` while it is healthy and save the
    normal message rate of each stream (kind is nav2, arm, slam or perception). Later pass baseline=<name> to a
    diagnose tool to be warned when a stream drifts far from it. Writes one small file in the baseline directory
    and nothing on the robot."""
    return core.learn_baseline(kind, name=name, ns=ns, seconds=seconds, domain_id=domain_id)


@mcp.tool(annotations=READ_ONLY)
def doctor_status() -> dict:
    """Which live doctors (nav2, arm, slam, perception) and offline tools can run on this machine right now.
    Call it first when a diagnose tool returns an error about a missing command."""
    return core.doctor_status()


@mcp.tool(annotations=READ_ONLY)
def list_baselines() -> dict:
    """List the baselines recorded with learn_baseline, with the normal rate of each stream."""
    return core.list_baselines()


@mcp.tool(annotations=READ_ONLY)
def explain_code(code: str) -> dict:
    """Explain a finding code from any doctor (for example CMD_ZERO, TF_FREEZE, CTRL_INACTIVE, DEPTH_POOR,
    RATE_DROP): which doctor raises it and the suggested next step. Offline and instant; call it after a
    diagnose tool when you want to explain a finding to the user. Unknown codes return the closest known ones."""
    return core.explain_code(code)


@mcp.resource("doctor://codes")
def code_catalog() -> dict:
    """Every finding code the doctors can raise, with the doctor and the suggested next step."""
    return core.catalog()


@mcp.prompt()
def why_isnt_my_robot_moving(domain_id: int = 0, ns: str = "") -> str:
    """A ready-made investigation: diagnose, explain the errors, then propose the next step."""
    where = f"ROS domain {domain_id}" + (f", namespace {ns}" if ns else "")
    return (f"My robot on {where} is not moving. Call diagnose_robot (ns={ns!r}, domain_id={domain_id}). "
            "If it reports no sensors or nothing visible, call ros_graph first to find the right domain. "
            "For each ERROR finding call explain_code, then tell me in plain words the most likely single cause, "
            "the evidence from the findings, and the one thing to check first. Do not change anything on the robot: "
            "these tools are read-only, so propose fixes rather than running them.")


@mcp.tool(annotations=READ_ONLY)
def grasp_trial(path: str) -> dict:
    """Offline: why did a pick-and-place trial fail, or did a reported success really succeed? Reads a JSON file with
    one trial record or a list (true object poses, gripper gap, MTC error, scene pose) and names the failure:
    FALSE_SUCCESS, EMPTY_GRASP, NEVER_LIFTED, DROPPED_IN_TRANSIT, TIP_AFTER_PLACE, MISSED_TARGET, SCENE_MISMATCH.
    Judges by true pose, never by what the controller logged. Uses graspdoc (optional)."""
    return extras.grasp_trial(path)


@mcp.tool(annotations=READ_ONLY)
def mjcf_lint(path: str) -> dict:
    """Offline: is this MuJoCo model (MJCF .xml) why a pick-and-place result looks wrong? Lints for a large timestep,
    massless free bodies, low friction, stiff contacts, objects that tip easily, actuator ranges beyond joint limits
    and initial penetration. Rule the model out before blaming the controller. Uses mjcf_doctor (optional)."""
    return extras.mjcf_lint(path)


@mcp.tool(annotations=READ_ONLY)
def ros_deps(path: str, ignore: list[str] | None = None) -> dict:
    """Offline: which ROS 2 packages in this source folder use a dependency their package.xml does not declare (or
    declare one never used)? Reads source files only, needs no ROS install. ignore lists package names to skip.
    Uses ros_deps_doctor (optional)."""
    return extras.ros_deps(path, ignore=ignore)


@mcp.tool(annotations=READ_ONLY)
def slam_score(bag: str, truth_pgm: str, truth_yaml: str, align: bool = False, max_ghost: int | None = None,
               min_travel: float = 10.0) -> dict:
    """Offline: did a recorded SLAM run build a map that matches the true walls? Reads a rosbag2 with /map,
    /ground_truth (Odometry) and /tf plus the true map (pgm + yaml). Returns wall match percent, ghost walls,
    travelled distance and the longest map-to-odom gap, and says PASS, FAIL or INVALID. align=true fits the map
    first. Needs ROS 2 sourced. Uses slam_score (optional)."""
    return extras.slam_score(bag, truth_pgm, truth_yaml, align=align, max_ghost=max_ghost, min_travel=min_travel)


@mcp.tool(annotations=READ_ONLY)
def imu_check(bag: str, imu: str = "/imu", ref: str = "/ground_truth", no_orientation: bool = False) -> dict:
    """Offline: is the IMU in this rosbag2 trustworthy before you blame lidar-inertial SLAM? Compares its yaw rate
    with a reference Odometry topic and checks time lag, scale and bias, yaw offset and gravity while still.
    Needs ROS 2 sourced. Uses lidar_imu_check (optional)."""
    return extras.imu_check(bag, imu=imu, ref=ref, no_orientation=no_orientation)


@mcp.tool(annotations=READ_ONLY)
def vslam_preflight(bag: str = "", yaml: str = "", log: str = "", max_lost: int = 5) -> dict:
    """Offline: setup mistakes behind visual SLAM losing tracking. With bag and yaml, checks the ORB-SLAM settings
    file against the camera in a recorded bag (intrinsics, image size, depth units, texture). With log, counts
    tracking-lost lines in a launch or ORB log. The bag check needs ROS 2 sourced. Uses vslam_preflight (optional)."""
    return extras.vslam_preflight(bag=bag, yaml=yaml, log=log, max_lost=max_lost)


@mcp.tool(annotations=READ_ONLY)
def probe_check(measured: str, reference: str, cols: list[str] | None = None, min_s: float = 30.0) -> dict:
    """Offline: did the measuring probe freeze during a run, so the score is untrustworthy? Flags a stretch where
    the measured signal (CSV, JSONL or probe.log) stays flat while the reference moved. cols names the columns
    (default x, y). Uses run_hygiene (optional)."""
    return extras.probe_check(measured, reference, cols=cols, min_s=min_s)


def main(argv=None):
    """stdio by default (Claude Code, Docker stdio). --transport streamable-http|sse serves a remote robot (Jetson)
    over the network; there is no authentication, so bind to localhost or put it behind a tunnel/VPN."""
    import argparse
    ap = argparse.ArgumentParser(prog="ros2-doctor-mcp")
    ap.add_argument("--transport", choices=("stdio", "streamable-http", "sse"), default="stdio")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--demo", action="store_true", help="print a sample diagnosis and exit (no robot, no ROS needed)")
    ap.add_argument("--status", action="store_true", help="print which doctors are installed and exit; exit 1 if one is missing")
    a = ap.parse_args(argv)
    if a.demo:
        print(core.demo())
        return
    if a.status:
        st = core.doctor_status()
        for kind, v in st["live_doctors"].items():
            word = {True: "installed", None: "not on PATH, will try `ros2 run`", False: "MISSING"}[v["installed"]]
            print(f"{kind:<11} {word}" + (f"  - {v['note']}" if v.get("note") else ""))
        for tool, v in st["offline_tools"].items():
            print(f"{tool:<18} {'installed' if v['installed'] else 'not installed (optional)'}")
        print(st["summary"])
        raise SystemExit(0 if st["ok"] else 1)
    if a.transport == "stdio":
        mcp.run()
        return
    try:                                  # mcp 1.x: host/port live in settings
        mcp.settings.host, mcp.settings.port = a.host, a.port
        mcp.run(transport=a.transport)
    except ValueError:                    # mcp 2.x: no such settings, they are passed to the transport
        mcp.run(transport=a.transport, host=a.host, port=a.port)


if __name__ == "__main__":
    main()
