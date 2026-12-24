"""Run the read-only robot doctors as subprocesses and normalise their JSON into one shape."""
import json
import math
import os
import re
import shlex
import shutil
import subprocess

DEFAULT_CMDS = {
    "nav2": ("ROS2_DOCTOR_NAV2_CMD", "nav2_doctor", ["ros2", "run", "nav2_doctor", "nav2_doctor"]),
    "arm": ("ROS2_DOCTOR_ARM_CMD", "armdoc", ["ros2", "run", "armdoc", "armdoc"]),
    "slam": ("ROS2_DOCTOR_SLAM_CMD", "slam_doctor", ["ros2", "run", "slam_doctor", "slam_doctor"]),
    "perception": ("ROS2_DOCTOR_PERCEPTION_CMD", "percept_doctor", ["ros2", "run", "percept_doctor", "percept_doctor"]),
}
MAX_SECONDS = 120.0
LEVEL_RANK = {"ERROR": 0, "WARN": 1, "INFO": 2, "OK": 3}


def base_cmd(kind):
    env, exe, fallback = DEFAULT_CMDS[kind]
    if os.environ.get(env):
        return shlex.split(os.environ[env])
    return [exe] if shutil.which(exe) else list(fallback)


BASELINE_NAME = re.compile(r"^[A-Za-z0-9_-]{1,40}$")


def baseline_dir():
    return os.environ.get("ROS2_DOCTOR_BASELINE_DIR") or os.path.join(os.path.expanduser("~"), ".ros2_doctor", "baselines")


def baseline_path(kind, name):
    """One file per doctor and name, always inside the baseline directory: the name is a label, never a path."""
    if kind not in DEFAULT_CMDS:
        raise ValueError(f"unknown doctor {kind!r}; use one of {', '.join(DEFAULT_CMDS)}")
    if not BASELINE_NAME.match(name or ""):
        raise ValueError("baseline name must be 1 to 40 letters, digits, '_' or '-'")
    return os.path.join(baseline_dir(), f"{name}.{kind}.json")


def build_args(kind, ns="", seconds=8.0, ready=False, moveit=False, baseline=None):
    seconds = max(1.0, min(float(seconds), MAX_SECONDS))
    args = base_cmd(kind)
    if ns:
        args += ["--ns", ns]
    if baseline:
        args += ["--baseline", "--baseline-file", baseline_path(kind, baseline)]
    args += ["--hints", "--json"]
    args += ["--ready", str(seconds)] if ready else ["--once", str(seconds)]
    if moveit and kind == "arm":
        args.append("--moveit")
    return args


def parse(kind, stdout):
    """Last JSON document on stdout -> {'ok': bool, 'findings': [{'level','code','msg','hint'}]}."""
    doc = None
    for line in stdout.splitlines():
        line = line.strip()
        if line[:1] in "{[":
            try:
                doc = json.loads(line)
            except ValueError:
                continue
    if doc is None:
        return None
    findings = doc.get("findings") if isinstance(doc, dict) else doc
    if not isinstance(findings, list):
        return None
    out = [{"level": f.get("level"), "code": f.get("code"), "msg": f.get("msg"), "hint": f.get("hint")}
           for f in findings if isinstance(f, dict)]
    out.sort(key=lambda f: LEVEL_RANK.get(f["level"], 9))   # causes (errors) before noise
    return {"ok": not any(f["level"] == "ERROR" for f in out), "findings": out}


def run(kind, ns="", seconds=8.0, ready=False, moveit=False, domain_id=None, baseline=None, runner=subprocess.run):
    seconds = max(1.0, min(float(seconds), MAX_SECONDS))      # the same value the doctor gets, so the timeout always exceeds it
    try:
        if baseline and not os.path.exists(baseline_path(kind, baseline)):
            return {"ok": None, "error": f"no {kind} baseline named {baseline!r}: record one with learn_baseline while the robot is healthy "
                                          "(list_baselines shows what exists)"}
        args = build_args(kind, ns, seconds, ready, moveit, baseline)
    except ValueError as e:
        return {"ok": None, "error": str(e)}
    env = dict(os.environ)
    if domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(int(domain_id))
    try:
        p = runner(args, capture_output=True, text=True, env=env, timeout=float(seconds) + 60)
    except FileNotFoundError:
        return {"ok": None, "error": f"could not start {args[0]!r}: is ROS 2 sourced and the doctor installed? Run the doctor_status tool (or `ros2-doctor-mcp --status`) to see which are missing, then follow the README Install section"}
    except subprocess.TimeoutExpired:
        return {"ok": None, "error": "the doctor did not finish in time"}
    res = parse(kind, p.stdout)
    if res is None:
        return {"ok": None, "error": "no JSON from the doctor: it ran but printed no report; check stderr, that the ROS domain has the stack you asked about (ros_graph shows what is visible), and that the doctor is a recent version", "exit_code": p.returncode,
                "stderr": p.stderr[-500:]}
    res["domain_id"] = env.get("ROS_DOMAIN_ID")
    return res


def learn_baseline(kind, name="default", ns="", seconds=30.0, domain_id=None, runner=subprocess.run):
    """Watch a HEALTHY robot and save what normal looks like (message rates). Writes one small file in the baseline
    directory and nothing on the robot."""
    seconds = max(5.0, min(float(seconds), MAX_SECONDS))
    try:
        path = baseline_path(kind, name)
    except ValueError as e:
        return {"ok": False, "error": str(e)}
    os.makedirs(os.path.dirname(path), exist_ok=True)
    args = base_cmd(kind) + (["--ns", ns] if ns else []) + ["--learn", str(seconds), "--baseline-file", path]
    env = dict(os.environ)
    if domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(int(domain_id))
    try:
        p = runner(args, capture_output=True, text=True, env=env, timeout=seconds + 60)
    except FileNotFoundError:
        return {"ok": False, "error": f"could not start {args[0]!r}: is ROS 2 sourced and the doctor installed? Run the doctor_status tool (or `ros2-doctor-mcp --status`) to see which are missing, then follow the README Install section"}
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "the doctor did not finish in time"}
    line = next((x for x in p.stdout.splitlines() if x.startswith("learned")), None)
    if line is None or not os.path.exists(path):
        return {"ok": False, "error": "nothing was learned (no streams seen long enough: is the robot running and the domain right?)",
                "exit_code": p.returncode, "stderr": p.stderr[-400:]}
    try:
        with open(path) as f:
            streams = {k: v["hz"] for k, v in json.load(f)["streams"].items()}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {"ok": False, "error": "the baseline file could not be read back"}
    return {"ok": True, "kind": kind, "name": name, "streams": streams, "summary": line}


def list_baselines():
    d = baseline_dir()
    out = []
    for fn in sorted(os.listdir(d)) if os.path.isdir(d) else []:
        m = re.match(r"^(.+)\.(nav2|arm|slam|perception)\.json$", fn)
        if not m:
            continue
        try:
            with open(os.path.join(d, fn)) as f:
                streams = {k: v["hz"] for k, v in json.load(f)["streams"].items()}
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
        out.append({"name": m.group(1), "kind": m.group(2), "streams": streams})
    return {"directory": d, "baselines": out}


# ---------- read-only graph listing ----------
def _run_text(args, env, runner, timeout=25):
    p = runner(args, capture_output=True, text=True, env=env, timeout=timeout)
    return [ln.strip() for ln in p.stdout.splitlines() if ln.strip()]


def graph(domain_id=None, runner=subprocess.run):
    """Nodes and topics visible on a ROS domain. Use it when a doctor says nothing is visible."""
    env = dict(os.environ)
    if domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(int(domain_id))
    try:
        nodes = _run_text(["ros2", "node", "list"], env, runner)
        topics = _run_text(["ros2", "topic", "list", "-t"], env, runner)
        services = _run_text(["ros2", "service", "list"], env, runner)
    except FileNotFoundError:
        return {"error": "ros2 not found: source your ROS 2 install first"}
    except subprocess.TimeoutExpired:
        return {"error": "ros2 did not answer in time"}
    return {"domain_id": env.get("ROS_DOMAIN_ID"), "nodes": nodes, "topics": topics, "services": services,
            "hint": None if nodes else "no nodes visible: check ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY and the RMW"}


# ---------- offline trajectory analysis (trajlens) ----------
def analyze_trajectory(path, urdf=None, rate=None, runner=subprocess.run):
    """Quality findings for a recorded joint trajectory file (CSV, JSON, rosbag2). Offline, reads only."""
    if not os.path.exists(path):
        return {"ok": None, "error": f"no such file: {path}"}
    import tempfile
    base = shlex.split(os.environ["ROS2_DOCTOR_TRAJLENS_CMD"]) if os.environ.get("ROS2_DOCTOR_TRAJLENS_CMD") \
        else (["trajlens"] if shutil.which("trajlens") else ["python3", "-m", "trajlens"])
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "r.json")
        args = base + ["analyze", path, "--json", out]
        if urdf:
            args += ["--urdf", urdf]
        if rate:
            args += ["--rate", str(float(rate))]
        try:
            runner(args, capture_output=True, text=True, timeout=120)
            doc = json.load(open(out))
        except (FileNotFoundError, ValueError, OSError):
            return {"ok": None, "error": "trajlens failed or is not installed (pip install git+https://github.com/darshmenon/trajlens)"}
        except subprocess.TimeoutExpired:
            return {"ok": None, "error": "trajlens did not finish in time"}
    findings = [{"level": f.get("level"), "code": f.get("code"), "msg": f.get("message"), "hint": f.get("hint")}
                for f in doc.get("findings", [])]
    keep = ("samples", "duration_s", "moving_time_s", "path_length_rad", "max_speed")
    return {"ok": not any(f["level"] == "ERROR" for f in findings), "findings": findings,
            "metrics": {k: doc[k] for k in keep if k in doc}}


# ---------- offline contact-force analysis (forcetrace) ----------
FORCE_KEYS = ("samples", "duration_s", "peak_force_n", "peak_axial_n", "peak_lateral_n", "time_in_contact_s",
              "impulse_ns", "first_contact_t", "inserted", "time_to_insert_s", "jammed", "jam_t",
              "steady_force_n", "overshoot_pct", "settling_time_s")


def analyze_force(path, cols=None, runner=subprocess.run):
    """Contact-force verdict for a recorded peg-in-hole / press / push run (CSV). Offline, reads only."""
    if not os.path.exists(path):
        return {"ok": None, "error": f"no such file: {path}"}
    import tempfile
    base = shlex.split(os.environ["ROS2_DOCTOR_FORCETRACE_CMD"]) if os.environ.get("ROS2_DOCTOR_FORCETRACE_CMD") \
        else (["forcetrace"] if shutil.which("forcetrace") else ["python3", "-m", "forcetrace"])
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "r.json")
        args = base + ["analyze", path, "--json", out] + (["--cols", cols] if cols else [])
        try:
            runner(args, capture_output=True, text=True, timeout=120)
            doc = json.load(open(out))
        except (FileNotFoundError, ValueError, OSError):
            return {"ok": None, "error": "forcetrace failed or is not installed (pip install git+https://github.com/darshmenon/forcetrace)"}
        except subprocess.TimeoutExpired:
            return {"ok": None, "error": "forcetrace did not finish in time"}
    findings = []
    if doc.get("jammed"):
        findings.append({"level": "ERROR", "code": "JAMMED", "hint": "reduce lateral force or add a search pattern (spiral)",
                         "msg": f"the run jammed at t={doc.get('jam_t')}s"})
    if doc.get("inserted") is False:
        findings.append({"level": "WARN", "code": "NOT_INSERTED", "hint": "check the alignment offset and insertion depth",
                         "msg": "the peg never reached the insertion depth"})
    return {"ok": not doc.get("jammed"), "findings": findings, "metrics": {k: doc[k] for k in FORCE_KEYS if k in doc}}


# ---------- reachability (reachlens) ----------
def _tool(env, exe, module_cmd):
    if os.environ.get(env):
        return shlex.split(os.environ[env])
    return [exe] if shutil.which(exe) else module_cmd


REACH_HINT = "reachlens did not run (pip install git+https://github.com/darshmenon/reachlens, needs MuJoCo)"


def check_reach(x, y, z, arm="ur3", tool_length=0.0, runner=subprocess.run):
    """Can a UR arm reach a tool-down pose? IK in MuJoCo through reachlens. Offline, no robot needed."""
    args = _tool("ROS2_DOCTOR_REACHLENS_CMD", "reachlens", ["python3", "-m", "reachlens"]) + [
        "check", "--arm", arm, "--tool-length", str(float(tool_length)), "--pose", str(float(x)), str(float(y)), str(float(z))]
    try:
        p = runner(args, capture_output=True, text=True, timeout=120)
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return {"ok": None, "error": REACH_HINT}
    if "No module named" in (p.stderr or ""):   # the `python3 -m` fallback runs, then fails to import
        return {"ok": None, "error": REACH_HINT, "stderr": p.stderr[-300:]}
    m = re.search(r"(UN)?REACHABLE\s+pos_err=([\d.]+) mm\s+ori_err=([\d.]+) deg", p.stdout)
    if not m:
        return {"ok": None, "error": "could not read reachlens output", "stderr": p.stderr[-300:]}
    res = {"ok": m.group(1) is None, "reachable": m.group(1) is None, "pos_err_mm": float(m.group(2)),
           "ori_err_deg": float(m.group(3))}
    extra = re.search(r"manipulability=([\w.+-]+)\s+cond=([\w.+-]+)\s+limit_margin=([\w.+-]+)", p.stdout)
    if extra:
        try:
            vals = [float(g) for g in extra.groups()]
        except ValueError:
            vals = None
        if vals:       # cond is inf at a singularity: report None, never a non-JSON Infinity
            res.update(manipulability=vals[0], cond=vals[1] if math.isfinite(vals[1]) else None, limit_margin=vals[2])
    q = re.search(r"q = \[([^\]]*)\]", p.stdout)
    if q and res["reachable"]:
        res["joint_angles_rad"] = [float(v) for v in q.group(1).split(",")]
    return res


# ---------- map scoring (nav_explore_eval) ----------
def score_map(map_yaml, truth_yaml, align=False, runner=subprocess.run):
    """Score a saved occupancy map against a ground-truth map: coverage, wall recall/precision, false-free area."""
    for f in (map_yaml, truth_yaml):
        if not os.path.exists(f):
            return {"ok": None, "error": f"no such file: {f}"}
    args = _tool("ROS2_DOCTOR_NAVEVAL_CMD", "nav_explore_eval", ["python3", "-m", "nav_explore_eval.cli"]) + [
        "score", map_yaml, truth_yaml, "--json"] + (["--align"] if align else [])
    try:
        p = runner(args, capture_output=True, text=True, timeout=300)
        doc = json.loads(p.stdout[p.stdout.index("{"):])
    except (FileNotFoundError, ValueError, subprocess.TimeoutExpired):
        return {"ok": None, "error": "nav_explore_eval failed or is not installed"}
    return {"ok": True, "metrics": doc}


# ---------- combined: detect the stacks on a domain and run every doctor that applies ----------
def detect(nodes, services=(), topics=()):
    """Which doctors apply, from the node and service names on the graph. The controller manager may live in a
    node with another name, so its list_controllers service counts too."""
    low = [n.lower() for n in nodes]
    has = lambda *keys: any(k in n for n in low for k in keys)   # noqa: E731
    return {"nav2": has("controller_server", "bt_navigator", "planner_server"),
            "arm": has("controller_manager") or any(s.endswith("/controller_manager/list_controllers") for s in services),
            "slam": has("slam_toolbox", "cartographer", "rtabmap", "orb_slam"),
            "perception": any("sensor_msgs/msg/Image" in t or "sensor_msgs/msg/PointCloud2" in t for t in topics),
            "moveit": has("move_group")}


def diagnose_all(ns="", seconds=8.0, domain_id=None, baseline=None, runner=subprocess.run):
    """Run nav2_doctor, armdoc, slam_doctor and percept_doctor on whatever is present and merge the findings."""
    from concurrent.futures import ThreadPoolExecutor
    g = graph(domain_id=domain_id, runner=runner)
    if "error" in g:
        return {"ok": None, "error": g["error"]}
    found = detect(g["nodes"], g.get("services", []), g.get("topics", []))
    kinds = [k for k in ("nav2", "arm", "slam", "perception") if found[k]]
    if not kinds:
        return {"ok": None, "stacks": [], "nodes_seen": len(g["nodes"]),
                "error": "no Nav2, ros2_control arm, SLAM or camera topics found on this domain; "
                         "check domain_id and ROS_LOCALHOST_ONLY (ros_graph lists what is visible)"}

    def has_baseline(kind):
        try:
            return bool(baseline) and os.path.exists(baseline_path(kind, baseline))
        except ValueError:
            return False
    applied = [k for k in kinds if has_baseline(k)]

    def one(kind):
        return kind, run(kind, ns=ns, seconds=seconds, moveit=found["moveit"], domain_id=domain_id,
                         baseline=baseline if kind in applied else None, runner=runner)
    with ThreadPoolExecutor(max_workers=len(kinds)) as ex:
        results = dict(ex.map(one, kinds))
    findings, errors = [], {}
    for kind, r in results.items():
        if r.get("ok") is None:
            errors[kind] = r.get("error", "failed")
            continue
        findings += [dict(f, source=kind) for f in r["findings"]]
    findings.sort(key=lambda f: LEVEL_RANK.get(f["level"], 9))
    n_err = sum(f["level"] == "ERROR" for f in findings)
    n_warn = sum(f["level"] == "WARN" for f in findings)
    ok = None if errors and not findings else (n_err == 0 and not errors)
    return {"ok": ok, "stacks": kinds + (["moveit"] if found["moveit"] else []),
            "summary": f"{n_err} error(s), {n_warn} warning(s) across {', '.join(kinds)}"
                       + (f"; could not run: {', '.join(errors)}" if errors else ""),
            "findings": findings, "could_not_run": errors, "domain_id": g.get("domain_id"),
            **({"baseline": {"name": baseline, "applied_to": applied}} if baseline else {})}


_CATALOG = []


def catalog():
    """{finding code: [{doctor, mcp_tool, next_step}]}, built from the doctors' hint tables (scripts/build_catalog.py)."""
    if not _CATALOG:
        import json
        import os
        with open(os.path.join(os.path.dirname(__file__), "codes.json")) as f:
            _CATALOG.append(json.load(f))
    return _CATALOG[0]


def explain_code(code):
    """What a finding code means and what to do next. Case-insensitive; unknown codes get the closest known ones."""
    import difflib
    cat = catalog()
    key = (code or "").strip().upper().strip("[]")
    if key in cat:
        return {"ok": True, "code": key, "entries": cat[key]}
    near = difflib.get_close_matches(key, list(cat), n=5, cutoff=0.5) or [c for c in cat if key and key in c][:5]
    return {"ok": False, "code": key, "error": f"unknown finding code {key!r}", "did_you_mean": near}


# ---------- which doctors are installed ----------
OFFLINE_TOOLS = {"analyze_force": ("forcetrace", "forcetrace"), "check_reach": ("reachlens", "reachlens"),
                 "analyze_trajectory": ("trajlens", "trajlens"), "score_map": ("nav_explore_eval", "nav_explore_eval")}


def doctor_status(which=None, find_spec=None):
    """Which live doctors and offline tools this server can run right now. Reads PATH and installed modules only."""
    which = which or shutil.which
    if find_spec is None:
        import importlib.util
        find_spec = importlib.util.find_spec
    live = {}
    for kind, (env, exe, _fallback) in DEFAULT_CMDS.items():
        if os.environ.get(env):
            live[kind] = {"installed": True, "via": f"${env}", "command": os.environ[env]}
        elif which(exe):
            live[kind] = {"installed": True, "via": "PATH", "command": exe}
        elif which("ros2"):
            live[kind] = {"installed": None, "via": "ros2 run", "command": f"ros2 run {exe} {exe}"}
        else:
            live[kind] = {"installed": False, "via": None, "command": None,
                          "note": f"{exe} not found and ros2 is not on PATH; source ROS 2 and your workspace"}
    offline = {}
    for tool, (exe, module) in OFFLINE_TOOLS.items():
        found = bool(which(exe)) or find_spec(module) is not None
        offline[tool] = {"installed": found}
    missing = [k for k, v in live.items() if v["installed"] is False]
    unsure = [k for k, v in live.items() if v["installed"] is None]
    if missing:
        summary = "missing: " + ", ".join(missing) + ". Install the doctor and source its workspace (see the README Install section)"
    elif unsure:
        summary = ("no doctor is missing, but " + ", ".join(unsure) + " can only be started with `ros2 run`; "
                   "that works if your workspace is sourced in the shell that runs this server")
    else:
        summary = "all live doctors are installed"
    return {"ok": not missing, "live_doctors": live, "offline_tools": offline, "summary": summary}


def demo():
    """Run the bundled sample (the output of an arm doctor on a robot whose controller was switched off) through the same
    normaliser and code explainer the tools use. Needs no robot, no ROS and no doctor installed."""
    import pathlib
    raw = (pathlib.Path(__file__).parent / "sample_arm.json").read_text(encoding="utf-8")
    res = parse("arm", json.dumps(json.loads(raw)))      # parse reads one JSON document per line
    lines = ["Demo: sample output of the arm doctor, run through the same code a real diagnose_arm call uses.",
             f"ok: {res['ok']}   ({sum(f['level'] == 'ERROR' for f in res['findings'])} error(s))", ""]
    for f in res["findings"]:
        entries = explain_code(f["code"]).get("entries") or [{}]
        lines.append(f"{f['level']:<5} {f['code']}   (raised by {entries[0].get('doctor', 'a doctor')})")
        lines.append(f"      what:  {f['msg']}")
        lines.append(f"      fix:   {f.get('hint') or entries[0].get('next_step') or 'see the doctor docs'}")
    lines += ["", "Next: connect it to your assistant (`claude mcp add ros2-doctor -- ros2-doctor-mcp`), "
                  "then ask why your robot is not moving. `ros2-doctor-mcp --status` shows which doctors are installed."]
    return "\n".join(lines)
