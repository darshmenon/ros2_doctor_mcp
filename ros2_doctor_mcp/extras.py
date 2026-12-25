"""Wrappers for the optional standalone tools. Each is imported when its tool is called, so the server installs and
runs without any of them. Everything here only reads files or the ROS graph."""
import importlib
import importlib.util
import os
import subprocess
import sys
import tempfile

from .core import LEVEL_RANK


class Unavailable(Exception):
    pass


def _load(name, module, needs, repo):
    """Import `module` and check it has `needs`: a clone folder in the working directory also imports, but is empty."""
    try:
        mod = importlib.import_module(module)
    except ImportError:
        mod = None
    if not hasattr(mod, needs):
        raise Unavailable(f"{name} is not installed: git clone https://github.com/darshmenon/{repo} "
                          "and add the clone to PYTHONPATH")
    return mod


def _finding(level, code, msg, hint=None):
    return {"level": level, "code": code, "msg": msg, "hint": hint}


def _result(findings, **extra):
    findings.sort(key=lambda f: LEVEL_RANK.get(f["level"], 9))
    return {"ok": not any(f["level"] == "ERROR" for f in findings), "findings": findings, **extra}


def _failed(msg):
    return {"ok": None, "error": msg}


def _missing(*paths):
    return next((_failed(f"no such file: {p}") for p in paths if not os.path.exists(p)), None)


def _env(domain_id):
    env = dict(os.environ)
    if domain_id is not None:
        env["ROS_DOMAIN_ID"] = str(int(domain_id))
    return env


# ---------- fleet_pulse ----------
FLEET_FLAGS = {
    "stuck": ("ERROR", "stayed idle for too long", "look at that robot's goal, path and obstacles around it"),
    "missing": ("ERROR", "stopped reporting", "check its power, network and telemetry process"),
    "slow": ("WARN", "moves far less often than the fleet median", "check speed limits, battery and repeated replanning"),
    "low_goal_rate": ("WARN", "recently reaches far fewer goals than the fleet median", "check task assignment and blocked routes"),
    "weak_signal": ("WARN", "has weak signal much more often than the rest", "check its antenna, radio and where it drives"),
}


def fleet_health(path):
    try:
        mod = _load("fleet_pulse", "fleet_pulse.health", "health", "fleet_pulse")
        if bad := _missing(path):
            return bad
        frames = mod.load(path)
        robots = mod.health(frames)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:  # any malformed file must come back as an answer, not a crash
        return _failed(f"not a fleet telemetry file ({type(e).__name__}: {e}); see fleet_pulse/schema.py")
    if not robots:
        return _failed("no robot frames in the file")
    findings = []
    for robot, r in robots.items():
        for flag in r["flags"]:
            level, text, hint = FLEET_FLAGS.get(flag, ("WARN", f"was flagged {flag}", None))
            findings.append(_finding(level, f"FLEET_{flag.upper()}", f"robot {robot} {text}", hint))
    return _result(findings, frames=len(frames), robots={str(k): v for k, v in robots.items()})


# ---------- qos_lint ----------
def qos_lint(path="", topics=None, domain_id=None, runner=subprocess.run):
    try:
        mod = _load("qos_lint", "qos_lint", "parse_dump", "qos_lint")
        with tempfile.TemporaryDirectory() as d:
            if path:
                if bad := _missing(path):
                    return bad
            else:  # live: a child process, so domain_id applies to this call only
                path = os.path.join(d, "graph.txt")
                args = [sys.executable, mod.__file__, "--save", path]
                for t in topics or []:
                    args.append(f"--topic={t}")
                p = runner(args, capture_output=True, text=True, env=_env(domain_id), timeout=180)
                if not os.path.exists(path):
                    return _failed(p.stderr.strip()[-500:] or "the live scan produced nothing")
            with open(path, encoding="utf-8") as f:
                parsed = mod.parse_dump(f.read())
        mismatches, warnings, pairs = mod.lint(parsed)
    except Unavailable as e:
        return _failed(str(e))
    except subprocess.TimeoutExpired:
        return _failed("the live scan did not finish in time; pass topics to scan fewer")
    except Exception as e:
        return _failed(f"qos_lint could not check this input ({type(e).__name__}: {e})")
    findings = [_finding("ERROR", f"QOS_{m.policy.upper().replace(' ', '_')}",
                         f"{m.topic}: {m.publisher} offers {m.offered}, {m.subscription} requests {m.requested}. {m.why}",
                         m.fix) for m in mismatches]
    findings += [_finding("WARN", "QOS_UNCHECKED", w) for w in warnings]
    return _result(findings, topics=len(parsed), pairs=pairs)


# ---------- tf_audit ----------
TF_HINTS = {
    "stale": ("ERROR", "check that the node publishing this transform is alive and its clock is right"),
    "duplicate_parent": ("ERROR", "find the two publishers of this child frame and remove one"),
    "loop": ("ERROR", "break the loop: a frame cannot be its own ancestor"),
    "time_jump": ("WARN", "check for mixed use_sim_time or a restarted clock source"),
    "base_frame": ("ERROR", "check the URDF and the static transforms that should join these frames"),
}


def tf_audit(dump="", base="base_link", root=None, max_age=1.0, duration=5.0, use_sim_time=False, domain_id=None,
             runner=subprocess.run):
    try:
        mod = _load("tf_audit", "tf_audit", "load_dump", "tf_audit")
        with tempfile.TemporaryDirectory() as d:
            if dump:
                if bad := _missing(dump):
                    return bad
            else:
                duration = max(1.0, min(float(duration), 120.0))
                dump = os.path.join(d, "tf.json")
                args = [sys.executable, mod.__file__, "--live", "--duration", str(duration), "--save", dump]
                if use_sim_time:
                    args.append("--use-sim-time")
                p = runner(args, capture_output=True, text=True, env=_env(domain_id), timeout=duration + 60)
                if not os.path.exists(dump):
                    return _failed(p.stderr.strip()[-500:] or "no transforms received")
            transforms, end_time = mod.load_dump(dump)
        if not transforms:
            return _failed("no transforms received")
        found = mod.audit(transforms, end_time, base, root, float(max_age))
    except Unavailable as e:
        return _failed(str(e))
    except subprocess.TimeoutExpired:
        return _failed("the live capture did not finish in time")
    except Exception as e:
        return _failed(f"tf_audit could not check this input ({type(e).__name__}: {e})")
    findings = []
    for f in found:
        level, hint = TF_HINTS.get(f.check, ("WARN", None))
        findings.append(_finding(level, f"TF_{f.check.upper()}", f.message, hint))
    return _result(findings, transforms=len(transforms),
                   frames=len({n for t in transforms for n in (t.parent, t.child)}))


# ---------- bag_diff ----------
def bag_diff(baseline, candidate, ignore=None, rate_tol=0.1, count_tol=0.1):
    try:
        mod = _load("bag_diff", "bag_diff", "read_bag", "bag_diff")
        if bad := _missing(baseline, candidate):
            return bad
        report = mod.compare(mod.read_bag(baseline), mod.read_bag(candidate), rate_tol=float(rate_tol),
                             count_tol=float(count_tol), ignore=ignore)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"bag_diff could not compare these bags ({type(e).__name__}: {e})")
    findings = [_finding("ERROR", f"BAG_{c['check'].upper()}", f"{c['subject']}: {c['detail']}")
                for c in report["checks"] if not c["ok"]]
    findings += [_finding("INFO", "BAG_NEW_TOPIC", f"{t}: not in the baseline") for t in report["new_topics"]]
    return _result(findings, checks=len(report["checks"]))


# ---------- hop_latency ----------
def hop_latency(path, chain):
    try:
        mod = _load("hop_latency", "hop_latency", "analyze", "hop_latency")
        if bad := _missing(path):
            return bad
        with open(path, encoding="utf-8") as f:
            report = mod.analyze(mod.load(f), list(chain))
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"hop_latency could not read this recording ({type(e).__name__}: {e})")
    findings = []
    if not report["end_to_end"]["count"]:
        findings.append(_finding("ERROR", "HOP_NO_PATH", "no message reached the last topic",
                                 "check that every node copies the input header stamp to its output"))
    if report["slowest"]:
        findings.append(_finding("INFO", "HOP_SLOWEST", f"slowest stage (median): {report['slowest']}"))
    if tail := report["tail"]:
        findings.append(_finding("INFO", "HOP_TAIL", f"slow tail: {tail['name']} adds {tail['excess_ms']:.2f} ms "
                                                     f"over its median on the {tail['messages']} worst messages"))
    for s in report["stages"]:
        if s["lost"]:
            findings.append(_finding("WARN", "HOP_LOST", f"{s['name']}: {s['lost']} message(s) did not come out"))
        if s["negative"]:
            findings.append(_finding("WARN", "HOP_CLOCK", f"{s['name']}: {s['negative']} negative latencies",
                                     "check clock sync and use_sim_time"))
    return _result(findings, stages=report["stages"], end_to_end=report["end_to_end"])


# ---------- launch_order ----------
def launch_order(path, deps):
    """`path` is a .py launch file (read as syntax, never executed) or a saved launch log."""
    try:
        mod = _load("launch_order", "launch_order", "load_deps", "launch_order")
        if bad := _missing(path, deps):
            return bad
        needs = mod.load_deps(deps)
        with open(path, errors="replace") as f:
            text = f.read()
        found = (mod.check_launch if path.endswith(".py") else mod.check_log)(text, needs)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"launch_order could not check this input ({type(e).__name__}: {e})")
    return _result([_finding("INFO" if f.level == "NOTE" else f.level, "LAUNCH_NOTE" if f.level == "NOTE" else "LAUNCH_ORDER",
                             f.message) for f in found])


# ---------- wait_graph ----------
def wait_graph(path, map_path="", t=None):
    """Who waits for whom in one telemetry frame: the frame with this t, else the first deadlock, else the last."""
    try:
        mod = _load("wait_graph", "wait_graph.graph", "wait_edges", "wait_graph")
        if bad := _missing(*[p for p in (path, map_path) if p]):
            return bad
        frames = mod.load_frames(path)
        free = mod.load_map(map_path) if map_path else None
        if not frames:
            return _failed("no frames in the file")
        if t is None:
            frame = mod.first_deadlock(frames, free) or frames[-1]
        else:
            frame = next((f for f in frames if f.get("t") == t), None)
            if frame is None:
                return _failed(f"no frame with t={t}")
        edges = mod.wait_edges(frame, free)
        cycles = mod.find_cycles(edges)
        chains = mod.chains(edges, cycles)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"wait_graph could not read this input ({type(e).__name__}: {e})")
    findings = [_finding("ERROR", "WAIT_DEADLOCK", "deadlock: " + " -> ".join(map(str, c + [c[0]])),
                         "make one robot in the cycle step aside, or add a swap or priority rule") for c in cycles]
    findings += [_finding("WARN", "WAIT_HELD_UP", f"robot {robot} is held up by chain " + " -> ".join(map(str, c)),
                          "clear the robot at the end of the chain first") for robot, c in chains.items()]
    return _result(findings, t=frame.get("t"), blocked=len(edges),
                   waits_for={str(k): v for k, v in edges.items()}, cycles=cycles)


# ---------- energy_pibt ----------
def energy_pibt(robots=6, chargers=3, seeds=3, ticks=400):
    """Simulation on the tool's built-in warehouse map; inputs are clamped to keep it short."""
    try:
        mod = _load("energy_pibt", "energy_pibt", "compare", "energy_pibt")
        if chargers not in (3, 5):
            return _failed("chargers must be 3 or 5 (the two layouts energy_pibt defines)")
        robots, seeds, ticks = max(1, min(int(robots), 20)), max(1, min(int(seeds), 10)), max(50, min(int(ticks), 1000))
        modes = mod.compare(counts=(robots,), seeds=seeds, ticks=ticks,
                            chargers=mod.CHARGERS if chargers == 3 else mod.MORE_CHARGERS)[robots]
        energy = modes["energy"]
        flat_share = energy["flat"] / (robots * seeds)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"energy_pibt did not run ({type(e).__name__}: {e})")
    findings = []
    if energy["collisions"]:
        findings.append(_finding("ERROR", "ENERGY_COLLISION", f"{energy['collisions']} collision(s) in energy-aware mode"))
    if flat_share > 0.1:
        findings.append(_finding("WARN", "ENERGY_FLAT", f"{flat_share:.0%} of robot-runs ended with a flat battery "
                                 "in energy-aware mode", "use more chargers or fewer robots"))
    return _result(findings, robots=robots, chargers=chargers, seeds=seeds, ticks=ticks, modes=modes,
                   note="simulation on a fixed 20x9 map, not a measurement of real robots")


# ---------- graspdoc ----------
def grasp_trial(path):
    try:
        mod = _load("graspdoc", "graspdoc.core", "diagnose", "graspdoc")
        if bad := _missing(path):
            return bad
        import json
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        trials = data if isinstance(data, list) else [data]
        trial_findings = []
        for i, t in enumerate(trials):
            if problems := mod.validate(t):
                trial_findings.append(_finding("ERROR", "GRASP_BAD_RECORD", f"trial {i}: " + "; ".join(problems)))
                continue
            for f in mod.diagnose(t):
                msg = f"trial {i}: {f.msg}" if len(trials) > 1 else f.msg
                trial_findings.append(_finding(f.level, f.code, msg, mod.HINTS.get(f.code)))
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"graspdoc could not read this file ({type(e).__name__}: {e})")
    return _result(trial_findings, trials=len(trials))


# ---------- mjcf_doctor ----------
def mjcf_lint(path):
    try:
        mod = _load("mjcf_doctor", "mjcf_doctor.core", "lint", "mjcf_doctor")
        if bad := _missing(path):
            return bad
        found = mod.lint(path)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"mjcf_doctor could not load this model ({type(e).__name__}: {e})")
    return _result([_finding(f.level, f.code, f.msg, mod.HINTS.get(f.code) if f.level != "INFO" else None)
                    for f in found])


# ---------- ros_deps_doctor ----------
def ros_deps(path, ignore=None):
    try:
        mod = _load("ros_deps_doctor", "ros_deps_doctor", "analyze", "ros_deps_doctor")
        if not os.path.isdir(path):
            return _failed(f"no such folder: {path}")
        pkgs, found = mod.analyze(path, ignore=tuple(ignore or ()))
        env = mod.build_envelope(pkgs, found, path)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"ros_deps_doctor did not run ({type(e).__name__}: {e})")
    level = {"error": "ERROR", "warn": "WARN"}
    findings = [_finding(level.get(f["severity"], "INFO"), f["code"],
                         f["message"], f.get("hint")) for f in env["findings"]]
    return _result(findings, packages=env["packages"], counts=env["counts"])


# ---------- tools that run a doctor's own command line (they read rosbag2 files or logs) ----------
SEV = {"error": "ERROR", "warn": "WARN", "info": "INFO"}


def _cli(module, repo, args, needs_ros=False, runner=subprocess.run, timeout=300):
    """Run `python3 -m module args` and return the CompletedProcess. The tool's folder goes on PYTHONPATH."""
    try:
        spec = importlib.util.find_spec(module)
    except (ImportError, ValueError):
        spec = None
    if spec is None or not spec.origin or not os.path.exists(spec.origin):
        raise Unavailable(f"{module} is not installed: git clone https://github.com/darshmenon/{repo} "
                          "and add the clone to PYTHONPATH")
    root = os.path.dirname(os.path.dirname(spec.origin))
    env = dict(os.environ)
    env["PYTHONPATH"] = root + os.pathsep + env.get("PYTHONPATH", "")
    try:
        with tempfile.TemporaryDirectory() as cwd:      # not the caller's folder: nothing there can shadow a module
            return runner([sys.executable, "-m", module, *args], capture_output=True, text=True, env=env,
                          cwd=cwd, timeout=timeout)
    except subprocess.TimeoutExpired:
        raise RuntimeError(f"{module} took longer than {timeout} s")


def _shared(proc, tool):
    """Read the last JSON line of a doctor that prints the shared doctor schema."""
    import json
    lines = [l for l in proc.stdout.splitlines() if l.strip().startswith("{")]
    if not lines:
        err = (proc.stderr or proc.stdout).strip().splitlines()
        raise RuntimeError(f"{tool} printed no result: {err[-1] if err else 'no output'}")
    return json.loads(lines[-1])


def _from_shared(data):
    return [_finding(SEV.get(f.get("severity"), "INFO"), f["code"], f["message"]) for f in data.get("findings", [])
            if f.get("severity") != "info" or f["code"].endswith("_PASS")]


def slam_score(bag, truth_pgm, truth_yaml, align=False, max_ghost=None, min_travel=10.0, runner=subprocess.run):
    try:
        if bad := _missing(bag, truth_pgm, truth_yaml):
            return bad
        args = [bag, "--truth-pgm", truth_pgm, "--truth-yaml", truth_yaml, "--json", "--min-travel", str(min_travel)]
        if align:
            args.append("--align")
        if max_ghost is not None:
            args += ["--max-ghost", str(int(max_ghost))]
        proc = _cli("slam_score", "slam_score", args, runner=runner)
        data = _shared(proc, "slam_score")
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"slam_score did not run ({type(e).__name__}: {e}). It needs ROS 2 sourced (rosbag2_py) "
                       "and a bag with /map, /ground_truth and /tf")
    keys = ("verdict", "within10_pct", "complete10_pct", "ghost_05", "travel_m", "max_map_odom_gap_s")
    return _result(_from_shared(data), **{k: data[k] for k in keys if k in data})


def imu_check(bag, imu="/imu", ref="/ground_truth", no_orientation=False, runner=subprocess.run):
    try:
        if bad := _missing(bag):
            return bad
        args = [bag, "--imu", imu, "--ref", ref] + (["--no-orientation"] if no_orientation else [])
        proc = _cli("lidar_imu_check", "lidar_imu_check", args, runner=runner)
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"lidar_imu_check did not run ({type(e).__name__}: {e})")
    findings = []
    for line in proc.stdout.splitlines():
        lvl, _, msg = line.partition(" ")
        if lvl in ("PASS", "WARN", "FAIL"):
            findings.append(_finding({"PASS": "INFO", "WARN": "WARN", "FAIL": "ERROR"}[lvl], "IMU_" + lvl, msg.strip(),
                                     "check the IMU frame, its clock and the topic names" if lvl != "PASS" else None))
    if not findings:
        err = (proc.stderr or proc.stdout).strip().splitlines()
        return _failed(f"lidar_imu_check printed no result: {err[-1] if err else 'no output'} (needs ROS 2 sourced)")
    return _result(findings)


def vslam_preflight(bag="", yaml="", log="", max_lost=5, runner=subprocess.run):
    try:
        if bool(bag) != bool(yaml):
            return _failed("give both bag and yaml (settings vs camera) or only log (tracking-loss count)")
        if not bag and not log:
            return _failed("give bag and yaml, or log")
        if bad := _missing(*[p for p in (bag, yaml, log) if p]):
            return bad
        findings = []
        if bag:
            data = _shared(_cli("vslam_preflight", "vslam_preflight", ["check", "--yaml", yaml, "--bag", bag, "--json"],
                                runner=runner), "vslam_preflight")
            findings += _from_shared(data)
        if log:
            proc = _cli("vslam_preflight", "vslam_preflight", ["lost-log", log, "--max-lost", str(int(max_lost))], runner=runner)
            line = next((l for l in proc.stdout.splitlines() if "LOST" in l), "")
            findings.append(_finding("ERROR" if proc.returncode else "INFO", "VSLAM_TRACKING_LOST" if proc.returncode else "VSLAM_TRACKING_OK",
                                     line or proc.stdout.strip()))
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"vslam_preflight did not run ({type(e).__name__}: {e}). The bag check needs ROS 2 sourced")
    return _result(findings)


def probe_check(measured, reference, cols=None, min_s=30.0, flat_tol=0.01, ref_move=0.5, runner=subprocess.run):
    import json
    try:
        if bad := _missing(measured, reference):
            return bad
        args = ["probe-check", measured, reference, "--json", "--min-s", str(min_s), "--flat-tol", str(flat_tol), "--ref-move", str(ref_move)]
        if cols:
            args += ["--cols", *cols]
        proc = _cli("run_hygiene", "run_hygiene", args, runner=runner)
        lines = [l for l in proc.stdout.splitlines() if l.strip().startswith("{")]
        if not lines:
            err = (proc.stderr or proc.stdout).strip().splitlines()
            return _failed(f"run_hygiene printed no result: {err[-1] if err else 'no output'}")
        data = json.loads(lines[-1])
    except Unavailable as e:
        return _failed(str(e))
    except Exception as e:
        return _failed(f"run_hygiene did not run ({type(e).__name__}: {e})")
    findings = [_finding("ERROR", "PROBE_FROZEN", f"measured signal flat from {w['start']:.0f} s to {w['end']:.0f} s "
                         f"while the reference moved {w['ref_move']:.2f}", "the probe, not the robot, may be what froze: do not score this run")
                for w in data["frozen"]]
    return _result(findings, samples=data["samples"])
