import json
import subprocess
from types import SimpleNamespace

from ros2_doctor_mcp import core


def fake(stdout, code=0):
    return lambda *a, **k: SimpleNamespace(stdout=stdout, stderr="", returncode=code)


def test_nav2_json_is_normalised():
    out = json.dumps({"ok": False, "findings": [{"level": "ERROR", "code": "ODOM_STALE", "msg": "m", "hint": "h"}]})
    r = core.run("nav2", runner=fake("log line\n" + out + "\n"))
    assert r["ok"] is False and r["findings"][0] == {"level": "ERROR", "code": "ODOM_STALE", "msg": "m", "hint": "h"}


def test_arm_list_json_is_normalised_and_ok_when_no_error():
    r = core.run("arm", runner=fake(json.dumps([{"level": "WARN", "code": "NEAR_LIMIT", "msg": "x"}])))
    assert r["ok"] is True and r["findings"][0]["hint"] is None


def test_garbage_output_is_an_error_not_a_crash():
    r = core.run("nav2", runner=fake("not json", code=2))
    assert r["ok"] is None and r["exit_code"] == 2


def test_missing_binary_and_timeout_are_reported():
    def nope(*a, **k):
        raise FileNotFoundError()

    def slow(*a, **k):
        raise subprocess.TimeoutExpired("x", 1)
    assert "could not start" in core.run("arm", runner=nope)["error"]
    assert "in time" in core.run("arm", runner=slow)["error"]


def test_args_clamp_seconds_and_flags(monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_ARM_CMD", "armdoc")
    a = core.build_args("arm", ns="/ur3", seconds=9999, moveit=True)
    assert a[:3] == ["armdoc", "--ns", "/ur3"] and "--moveit" in a
    assert a[a.index("--once") + 1] == str(core.MAX_SECONDS)
    assert "--ready" in core.build_args("arm", ready=True)
    assert "--moveit" not in core.build_args("nav2", moveit=True)


def test_domain_id_goes_to_the_environment():
    seen = {}

    def runner(args, **k):
        seen.update(k["env"])
        return SimpleNamespace(stdout="[]", stderr="", returncode=0)
    r = core.run("arm", domain_id=77, runner=runner)
    assert seen["ROS_DOMAIN_ID"] == "77" and r["domain_id"] == "77"


def test_graph_lists_nodes_and_topics_and_hints_when_empty():
    def runner(args, **k):
        out = "/a\n/b\n" if args[1] == "node" else "/tf [tf2_msgs/msg/TFMessage]\n"
        return SimpleNamespace(stdout=out, stderr="", returncode=0)
    g = core.graph(domain_id=5, runner=runner)
    assert g["nodes"] == ["/a", "/b"] and g["topics"] == ["/tf [tf2_msgs/msg/TFMessage]"] and g["hint"] is None
    empty = core.graph(runner=lambda *a, **k: SimpleNamespace(stdout="", stderr="", returncode=0))
    assert "ROS_DOMAIN_ID" in empty["hint"]
    only_defaults = core.graph(runner=lambda a, **k: SimpleNamespace(stdout="/rosout [x]\n" if a[1] == "topic" else "", stderr="", returncode=0))
    assert only_defaults["hint"]


def test_analyze_trajectory_reports_missing_file_and_normalises(tmp_path):
    assert "no such file" in core.analyze_trajectory(str(tmp_path / "nope.csv"))["error"]
    f = tmp_path / "t.csv"
    f.write_text("t,j1\n0,0\n")

    def runner(args, **k):
        out = args[args.index("--json") + 1]
        json.dump({"samples": 3, "duration_s": 1.0, "findings": [
            {"level": "WARN", "code": "JERK_SPIKE", "message": "m", "hint": "h"}]}, open(out, "w"))
        return SimpleNamespace(stdout="", stderr="", returncode=0)
    r = core.analyze_trajectory(str(f), urdf="u.urdf", runner=runner)
    assert r["ok"] is True and r["findings"][0]["msg"] == "m" and r["metrics"] == {"samples": 3, "duration_s": 1.0}


def test_slam_command_and_flags(monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_SLAM_CMD", "slam_doctor")
    a = core.build_args("slam", ns="robot1", seconds=5)
    assert a[:3] == ["slam_doctor", "--ns", "robot1"] and "--once" in a and "--moveit" not in a


def test_analyze_force_flags_a_jam_and_normalises(tmp_path):
    assert "no such file" in core.analyze_force(str(tmp_path / "x.csv"))["error"]
    f = tmp_path / "r.csv"
    f.write_text("t,Fz\n0,0\n")

    def runner(args, **k):
        json.dump({"samples": 9, "jammed": True, "jam_t": 3.5, "inserted": False, "peak_force_n": 22.0, "extra": 1},
                  open(args[args.index("--json") + 1], "w"))
        return SimpleNamespace(stdout="", stderr="", returncode=0)
    r = core.analyze_force(str(f), cols="t=t,f_axial=Fz", runner=runner)
    assert r["ok"] is False and {x["code"] for x in r["findings"]} == {"JAMMED", "NOT_INSERTED"}
    assert r["metrics"]["peak_force_n"] == 22.0 and "extra" not in r["metrics"]


def test_errors_come_first():
    doc = [{"level": "WARN", "code": "A", "msg": ""}, {"level": "ERROR", "code": "B", "msg": ""},
           {"level": "WARN", "code": "C", "msg": ""}]
    assert [f["code"] for f in core.parse("arm", json.dumps(doc))["findings"]] == ["B", "A", "C"]


def test_check_reach_parses_reachable_and_unreachable():
    ok = "REACHABLE  pos_err=0.03 mm  ori_err=0.00 deg\nmanipulability=0.0148  cond=13.1  limit_margin=0.41\nq = [-0.04, -1.5, 1.8, -1.9, -1.57, -1.6]\n"
    r = core.check_reach(0.3, 0.1, 0.25, runner=fake(ok))
    assert r["ok"] is True and r["cond"] == 13.1 and len(r["joint_angles_rad"]) == 6
    bad = core.check_reach(1.5, 0, 0.2, runner=fake("UNREACHABLE  pos_err=764.27 mm  ori_err=180.00 deg\n"))
    assert bad["ok"] is False and bad["pos_err_mm"] == 764.27 and "joint_angles_rad" not in bad
    assert core.check_reach(0, 0, 0, runner=fake("garbage"))["ok"] is None


def test_score_map_reads_json_and_checks_files(tmp_path):
    assert "no such file" in core.score_map(str(tmp_path / "a.yaml"), str(tmp_path / "b.yaml"))["error"]
    a = tmp_path / "a.yaml"
    a.write_text("x")
    r = core.score_map(str(a), str(a), align=True, runner=fake('log\n{"coverage_pct": 91.5, "wall_f1_pct": 80.0}'))
    assert r["ok"] is True and r["metrics"]["coverage_pct"] == 91.5


def test_detect_picks_doctors_from_node_names():
    d = core.detect(["/controller_server", "/bt_navigator", "/controller_manager", "/move_group", "/slam_toolbox"])
    assert d == {"nav2": True, "arm": True, "slam": True, "perception": False, "moveit": True}
    assert core.detect(["/foo"]) == {"nav2": False, "arm": False, "slam": False, "perception": False, "moveit": False}


def make_runner(nodes, nav2_findings=(), arm_findings=(), services=()):
    def runner(args, **k):
        if args[:2] == ["ros2", "node"]:
            return SimpleNamespace(stdout="\n".join(nodes), stderr="", returncode=0)
        if args[:2] == ["ros2", "topic"]:
            return SimpleNamespace(stdout="/tf [x]", stderr="", returncode=0)
        if args[:2] == ["ros2", "service"]:
            return SimpleNamespace(stdout="\n".join(services), stderr="", returncode=0)
        cmd = " ".join(args)
        doc = list(arm_findings) if "armdoc" in cmd else list(nav2_findings)
        return SimpleNamespace(stdout=json.dumps(doc), stderr="", returncode=0)
    return runner


def test_diagnose_all_merges_and_tags_sources(monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_NAV2_CMD", "nav2_doctor")
    monkeypatch.setenv("ROS2_DOCTOR_ARM_CMD", "armdoc")
    r = core.diagnose_all(runner=make_runner(
        ["/controller_server", "/controller_manager", "/move_group"],
        nav2_findings=[{"level": "WARN", "code": "AMCL_UNCERTAIN", "msg": "a"}],
        arm_findings=[{"level": "ERROR", "code": "CTRL_INACTIVE", "msg": "b"}]))
    assert r["ok"] is False and r["stacks"] == ["nav2", "arm", "moveit"]
    assert [(f["source"], f["code"]) for f in r["findings"]] == [("arm", "CTRL_INACTIVE"), ("nav2", "AMCL_UNCERTAIN")]
    assert r["summary"].startswith("1 error(s), 1 warning(s)")


def test_diagnose_all_with_nothing_found_explains_why():
    r = core.diagnose_all(runner=make_runner(["/talker"]))
    assert r["ok"] is None and "domain_id" in r["error"] and r["stacks"] == []


def test_server_imports_and_registers_every_tool():
    """Catches an incompatible mcp release (2.x renamed FastMCP) before users do."""
    import asyncio
    from ros2_doctor_mcp import server
    names = {t.name for t in asyncio.run(server.mcp.list_tools())}
    assert {"diagnose_robot", "diagnose_nav2", "diagnose_arm", "diagnose_slam", "ros_graph"} <= names
    assert "diagnose_perception" in names and len(names) == 31 and "doctor_status" in names


def test_arm_is_detected_from_the_controller_manager_service_when_the_node_is_named_differently():
    assert core.detect(["/fake_arm"], ["/controller_manager/list_controllers"])["arm"] is True
    assert core.detect(["/fake_arm"], ["/ur3/controller_manager/list_controllers"])["arm"] is True
    assert core.detect(["/fake_arm"], [])["arm"] is False
    r = core.diagnose_all(runner=make_runner(["/fake_arm"], arm_findings=[], services=["/controller_manager/list_controllers"]))
    assert r["stacks"] == ["arm"] and r["ok"] is True


def test_perception_is_detected_from_sensor_topics_and_merged(monkeypatch):
    topics = ["/cam/image_raw [sensor_msgs/msg/Image]", "/tf [tf2_msgs/msg/TFMessage]"]
    assert core.detect(["/x"], [], topics)["perception"] is True
    assert core.detect(["/x"], [], ["/scan [sensor_msgs/msg/LaserScan]"])["perception"] is False
    monkeypatch.setenv("ROS2_DOCTOR_PERCEPTION_CMD", "percept_doctor")

    def runner(args, **k):
        if args[:2] == ["ros2", "node"]:
            return SimpleNamespace(stdout="/x", stderr="", returncode=0)
        if args[:2] == ["ros2", "topic"]:
            return SimpleNamespace(stdout="\n".join(topics), stderr="", returncode=0)
        if args[:2] == ["ros2", "service"]:
            return SimpleNamespace(stdout="", stderr="", returncode=0)
        doc = {"ok": False, "findings": [{"level": "ERROR", "code": "STREAM_STALE", "msg": "m"}]}
        return SimpleNamespace(stdout=json.dumps(doc), stderr="", returncode=0)
    r = core.diagnose_all(runner=runner)
    assert r["stacks"] == ["perception"] and r["findings"][0]["source"] == "perception" and r["ok"] is False


def test_explain_code_known_lowercase_and_bracketed():
    r = core.explain_code("cmd_zero")
    assert r["ok"] and r["code"] == "CMD_ZERO" and r["entries"][0]["doctor"] == "nav2_doctor" and r["entries"][0]["next_step"]
    assert core.explain_code("[TF_FREEZE]")["ok"]


def test_explain_code_unknown_suggests_close_codes():
    r = core.explain_code("CMD_ZER")
    assert r["ok"] is False and "CMD_ZERO" in r["did_you_mean"]
    assert core.explain_code("")["ok"] is False


def test_catalog_covers_every_doctor_and_has_a_next_step_everywhere():
    cat = core.catalog()
    assert {e["doctor"] for v in cat.values() for e in v} == {"nav2_doctor", "armdoc", "slam_doctor", "percept_doctor"}
    assert all(e["next_step"] and e["mcp_tool"].startswith("diagnose_") for v in cat.values() for e in v)
    assert len(cat) > 60


def test_catalog_matches_the_doctors_when_they_are_importable():
    import importlib
    import pytest
    for module in ("nav2_doctor.doctor", "armdoc.core", "slam_doctor.core", "percept_doctor.core"):
        try:
            hints = importlib.import_module(module).HINTS
        except ImportError:
            pytest.skip(f"{module} not importable")
        for code in hints:
            assert code in core.catalog(), f"{code} missing: run scripts/build_catalog.py"


def test_server_exposes_explain_tool_resource_and_prompt():
    import asyncio
    from ros2_doctor_mcp import server
    tools = {t.name for t in asyncio.run(server.mcp.list_tools())}
    assert {"explain_code", "diagnose_robot"} <= tools
    assert "doctor://codes" in {str(r.uri) for r in asyncio.run(server.mcp.list_resources())}
    prompts = {p.name for p in asyncio.run(server.mcp.list_prompts())}
    assert "why_isnt_my_robot_moving" in prompts
    text = server.why_isnt_my_robot_moving(domain_id=7, ns="r1")
    assert "domain 7" in text and "explain_code" in text and "read-only" in text


# ---- baselines ----------------------------------------------------------------------------------

def test_baseline_names_are_labels_not_paths(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path))
    assert core.baseline_path("nav2", "lab_1").startswith(str(tmp_path))
    import pytest
    for bad in ("../x", "a/b", "", "x" * 41, "a b", "/etc/passwd"):
        with pytest.raises(ValueError):
            core.baseline_path("nav2", bad)
    with pytest.raises(ValueError):
        core.baseline_path("rm", "ok")


def test_learn_baseline_runs_the_doctor_and_reads_the_file_back(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path / "b"))
    seen = {}

    def runner(args, **k):
        seen["args"] = args
        path = args[args.index("--baseline-file") + 1]
        with open(path, "w") as f:
            json.dump({"version": 1, "streams": {"scan": {"hz": 10.0, "jitter": 0.0, "n": 99}}}, f)
        return SimpleNamespace(stdout="learned 1 streams -> x: scan 10 Hz\n", stderr="", returncode=0)
    r = core.learn_baseline("nav2", name="lab", seconds=1, runner=runner)
    assert r["ok"] and r["streams"] == {"scan": 10.0}
    assert "--learn" in seen["args"] and float(seen["args"][seen["args"].index("--learn") + 1]) >= 5.0      # clamped up
    assert core.list_baselines()["baselines"] == [{"name": "lab", "kind": "nav2", "streams": {"scan": 10.0}}]


def test_learn_baseline_reports_when_nothing_was_learned(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path))
    r = core.learn_baseline("arm", runner=fake("learned 0 streams -> x: \n"))
    assert r["ok"] is False and "nothing was learned" in r["error"]
    assert core.learn_baseline("arm", name="../evil")["ok"] is False


def test_run_with_baseline_adds_flags_and_a_missing_baseline_is_a_clear_error(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path))
    r = core.run("slam", baseline="nope", runner=fake("{}"))
    assert r["ok"] is None and "learn_baseline" in r["error"]
    open(core.baseline_path("slam", "lab"), "w").write("{}")
    got = {}

    def runner(args, **k):
        got["args"] = args
        return SimpleNamespace(stdout=json.dumps({"ok": True, "findings": []}), stderr="", returncode=0)
    assert core.run("slam", baseline="lab", runner=runner)["ok"] is True
    assert "--baseline" in got["args"] and got["args"][got["args"].index("--baseline-file") + 1].endswith("lab.slam.json")


def test_diagnose_all_applies_a_baseline_only_to_doctors_that_have_one(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path))
    open(core.baseline_path("nav2", "lab"), "w").write("{}")          # nav2 has one, arm does not
    monkeypatch.setattr(core, "graph", lambda **k: {"nodes": ["/controller_server", "/controller_manager"], "services": [], "topics": []})
    calls = []

    def runner(args, **k):
        calls.append(args)
        return SimpleNamespace(stdout=json.dumps({"ok": True, "findings": []}), stderr="", returncode=0)
    r = core.diagnose_all(baseline="lab", runner=runner)
    assert r["baseline"] == {"name": "lab", "applied_to": ["nav2"]}
    assert sum("--baseline" in c for c in calls) == 1


def test_missing_offline_tools_point_to_the_github_install(tmp_path):
    def nope(*a, **k):
        raise FileNotFoundError()
    f = tmp_path / "t.csv"
    f.write_text("t,j1\n0,0\n")
    errors = {"trajlens": core.analyze_trajectory(str(f), runner=nope)["error"],
              "forcetrace": core.analyze_force(str(f), runner=nope)["error"],
              "reachlens": core.check_reach(0.3, 0.1, 0.2, runner=nope)["error"]}
    for name, error in errors.items():
        assert f"pip install git+https://github.com/darshmenon/{name}" in error
        assert f"pip install {name}" not in error


def test_check_reach_gives_install_hint_when_module_is_missing():
    def missing(args, **kw):
        return subprocess.CompletedProcess(args, 1, "", "/usr/bin/python3: No module named reachlens\n")
    r = core.check_reach(0.3, 0.1, 0.2, runner=missing)
    assert r["ok"] is None and "pip install" in r["error"]


def test_run_timeout_follows_the_clamped_seconds():
    seen = {}

    def runner(args, **kw):
        seen.update(kw)
        return SimpleNamespace(stdout='{"findings": []}', stderr="", returncode=0)
    core.run("nav2", seconds=-100, runner=runner)
    assert seen["timeout"] == 61.0
    core.run("nav2", seconds=float("nan"), runner=runner)
    assert seen["timeout"] == 61.0
    core.run("nav2", seconds=1e9, runner=runner)
    assert seen["timeout"] == core.MAX_SECONDS + 60


def test_list_baselines_skips_malformed_files(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS2_DOCTOR_BASELINE_DIR", str(tmp_path))
    (tmp_path / "a.nav2.json").write_text('{"streams":{"x":5}}')
    (tmp_path / "b.nav2.json").write_text('{"streams":[]}')
    (tmp_path / "c.arm.json").write_text('{"streams":{"joint_states":{"hz":50}}}')
    assert [b["name"] for b in core.list_baselines()["baselines"]] == ["c"]


def test_parse_ignores_documents_without_a_findings_list():
    assert core.parse("nav2", '{"ok": true}') is None
    assert core.parse("nav2", '[1, {"level": "WARN", "code": "X"}]')["findings"][0]["code"] == "X"


def test_check_reach_at_a_singularity_reports_no_infinity():
    out = ("REACHABLE  pos_err=0.10 mm  ori_err=0.01 deg\nmanipulability=0.0000  cond=inf  limit_margin=0.50\n"
           "q = [0.0, 1.0]\n")
    r = core.check_reach(0.1, 0.1, 0.1, runner=fake(out))
    assert r["cond"] is None and r["manipulability"] == 0.0 and r["limit_margin"] == 0.5
    json.dumps(r, allow_nan=False)


def test_doctor_status_reports_path_env_fallback_and_missing(monkeypatch):
    for env in ("ROS2_DOCTOR_NAV2_CMD", "ROS2_DOCTOR_ARM_CMD", "ROS2_DOCTOR_SLAM_CMD", "ROS2_DOCTOR_PERCEPTION_CMD"):
        monkeypatch.delenv(env, raising=False)
    monkeypatch.setenv("ROS2_DOCTOR_ARM_CMD", "python3 fake_arm.py")
    on_path = {"nav2_doctor", "ros2"}
    st = core.doctor_status(which=lambda e: e if e in on_path else None, find_spec=lambda m: None)
    live = st["live_doctors"]
    assert live["nav2"]["via"] == "PATH" and live["nav2"]["installed"] is True
    assert live["arm"]["via"] == "$ROS2_DOCTOR_ARM_CMD"
    assert live["slam"]["installed"] is None and live["slam"]["via"] == "ros2 run"
    assert st["ok"] is True and st["offline_tools"]["check_reach"]["installed"] is False
    st = core.doctor_status(which=lambda e: None, find_spec=lambda m: object())
    assert st["ok"] is False and "slam" in st["summary"] and st["offline_tools"]["check_reach"]["installed"] is True


def test_every_live_doctor_has_a_diagnose_tool():
    import pathlib
    server = (pathlib.Path(core.__file__).parent / "server.py").read_text(encoding="utf-8")
    for tool in ("diagnose_nav2", "diagnose_arm", "diagnose_slam", "diagnose_perception"):
        assert f"def {tool}(" in server


def test_demo_needs_nothing_and_shows_what_and_fix(capsys):
    from ros2_doctor_mcp import server
    server.main(["--demo"])
    out = capsys.readouterr().out
    assert "CTRL_INACTIVE" in out and "what:" in out and "fix:" in out and "Traceback" not in out


def test_status_exit_code_follows_missing_doctors(monkeypatch, capsys):
    import pytest
    from ros2_doctor_mcp import server
    monkeypatch.setattr(core.shutil, "which", lambda exe: None)
    for env in ("ROS2_DOCTOR_NAV2_CMD", "ROS2_DOCTOR_ARM_CMD", "ROS2_DOCTOR_SLAM_CMD", "ROS2_DOCTOR_PERCEPTION_CMD"):
        monkeypatch.delenv(env, raising=False)
    with pytest.raises(SystemExit) as stop:
        server.main(["--status"])
    assert stop.value.code == 1 and "MISSING" in capsys.readouterr().out


def test_missing_doctor_error_says_what_to_do():
    def boom(*a, **k):
        raise FileNotFoundError()
    err = core.run("arm", runner=boom)["error"]
    assert "doctor_status" in err and "README" in err
