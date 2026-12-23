"""MCP server: ask 'why isn't my robot moving?' and get a diagnosis. Read-only, never publishes."""
try:  # mcp 2.x renamed FastMCP to MCPServer; the decorator API is unchanged
    from mcp.server import MCPServer as FastMCP
except ImportError:  # mcp 1.x
    from mcp.server.fastmcp import FastMCP

from mcp.types import ToolAnnotations

from . import core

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


def main(argv=None):
    """stdio by default (Claude Code, Docker stdio). --transport streamable-http|sse serves a remote robot (Jetson)
    over the network; there is no authentication, so bind to localhost or put it behind a tunnel/VPN."""
    import argparse
    ap = argparse.ArgumentParser(prog="ros2-doctor-mcp")
    ap.add_argument("--transport", choices=("stdio", "streamable-http", "sse"), default="stdio")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8000)
    a = ap.parse_args(argv)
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
