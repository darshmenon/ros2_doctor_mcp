"""The optional tools. Tests that need one skip when it is not importable."""
import json
import sys

import pytest

from ros2_doctor_mcp import extras


def need(module, attr):
    mod = pytest.importorskip(module)
    if not hasattr(mod, attr):
        pytest.skip(f"{module} is not on PYTHONPATH")


def write(path, text):
    path.write_text(text)
    return str(path)


def codes(res):
    return {f["code"] for f in res["findings"]}


@pytest.mark.parametrize("call,module", [
    (lambda: extras.fleet_health("x"), "fleet_pulse.health"),
    (lambda: extras.qos_lint("x"), "qos_lint"),
    (lambda: extras.tf_audit("x"), "tf_audit"),
    (lambda: extras.bag_diff("x", "y"), "bag_diff"),
    (lambda: extras.hop_latency("x", ["/a"]), "hop_latency"),
    (lambda: extras.launch_order("x", "y"), "launch_order"),
    (lambda: extras.wait_graph("x"), "wait_graph.graph"),
    (lambda: extras.energy_pibt(), "energy_pibt"),
])
def test_absent_tool_returns_install_hint(monkeypatch, call, module):
    monkeypatch.setitem(sys.modules, module, None)
    res = call()
    assert res["ok"] is None and "git clone https://github.com/darshmenon/" in res["error"]


def fleet(path, ticks=60):
    """Four robots: 2 never moves, 3 stops reporting at tick 20."""
    lines = []
    for t in range(ticks):
        robots = [{"id": i, "x": 0 if i == 2 else t, "y": i, "goal": [99, i], "idle_ticks": t if i == 2 else 0,
                   "state": "stalled" if i == 2 else "moving", "signal": 0.9}
                  for i in range(4) if not (i == 3 and t >= 20)]
        lines.append(json.dumps({"t": t, "robots": robots}))
    return write(path, "\n".join(lines))


def test_fleet_health(tmp_path):
    need("fleet_pulse.health", "health")
    res = extras.fleet_health(fleet(tmp_path / "f.jsonl"))
    assert res["ok"] is False and {"FLEET_STUCK", "FLEET_MISSING"} <= codes(res)
    assert extras.fleet_health(write(tmp_path / "bad", "[1]\n"))["ok"] is None


def endpoint(node, kind, reliability):
    return (f"Node name: {node}\nNode namespace: /\nTopic type: x\nEndpoint type: {kind}\nQoS profile:\n"
            f"  Reliability: {reliability}\n  Durability: VOLATILE\n  Liveliness: AUTOMATIC\n"
            "  Deadline: Infinite\n  Liveliness lease duration: Infinite\n")


def test_qos_lint(tmp_path):
    need("qos_lint", "parse_dump")
    dump = ("Topic: /scan\nType: x\nPublisher count: 1\n" + endpoint("lidar", "PUBLISHER", "BEST_EFFORT")
            + "Subscription count: 1\n" + endpoint("costmap", "SUBSCRIPTION", "RELIABLE"))
    res = extras.qos_lint(write(tmp_path / "g.txt", dump))
    assert res["ok"] is False and codes(res) == {"QOS_RELIABILITY"} and res["pairs"] == 1
    assert extras.qos_lint(write(tmp_path / "bad.txt", "nothing"))["ok"] is None


def test_qos_lint_live_scan_uses_the_domain(tmp_path):
    need("qos_lint", "parse_dump")
    seen = {}

    def runner(args, env, **kw):
        seen.update(domain=env["ROS_DOMAIN_ID"], args=args)
        return type("P", (), {"stderr": "`ros2` not found"})()

    res = extras.qos_lint(topics=["/scan"], domain_id=7, runner=runner)
    assert seen["domain"] == "7" and "--topic=/scan" in seen["args"] and "ros2" in res["error"]


def test_tf_audit(tmp_path):
    need("tf_audit", "load_dump")
    edge = lambda p, c: {"parent": p, "child": c, "stamp": 10.0, "received": 10.0, "static": True}   # noqa: E731
    dump = json.dumps({"end_time": 10.0, "transforms": [edge("odom", "base_link"), edge("map", "base_link")]})
    res = extras.tf_audit(write(tmp_path / "tf.json", dump))
    assert res["ok"] is False and "TF_DUPLICATE_PARENT" in codes(res)


def test_bag_diff_bad_input(tmp_path):
    need("bag_diff", "read_bag")
    a = write(tmp_path / "a.mcap", "not a bag")
    assert extras.bag_diff(a, a)["ok"] is None
    assert "no such file" in extras.bag_diff(a, str(tmp_path / "nope"))["error"]


def test_bag_diff_missing_topic(tmp_path):
    need("bag_diff", "read_bag")
    import sqlite3

    def bag(path, topics):
        db = sqlite3.connect(path)
        db.execute("CREATE TABLE topics (id INTEGER, name TEXT, type TEXT)")
        db.execute("CREATE TABLE messages (topic_id INTEGER, timestamp INTEGER, data BLOB)")
        for i, name in enumerate(topics):
            db.execute("INSERT INTO topics VALUES (?, ?, 'std_msgs/msg/String')", (i, name))
            db.executemany("INSERT INTO messages VALUES (?, ?, x'00')", [(i, t * 10**8) for t in range(20)])
        db.commit()
        db.close()
        return str(path)

    res = extras.bag_diff(bag(tmp_path / "a.db3", ["/scan", "/cmd_vel"]), bag(tmp_path / "b.db3", ["/scan"]))
    assert res["ok"] is False and codes(res) == {"BAG_MISSING"}


def test_hop_latency(tmp_path):
    need("hop_latency", "analyze")
    rec = [json.dumps({"topic": t, "stamp_ns": i * 10**9, "recv_ns": i * 10**9 + d})
           for i in range(1, 11) for t, d in (("/a", 10**6), ("/b", 31 * 10**6))]
    res = extras.hop_latency(write(tmp_path / "r.jsonl", "\n".join(rec)), ["/a", "/b"])
    assert res["ok"] is True and "HOP_SLOWEST" in codes(res) and res["end_to_end"]["count"] == 10
    assert extras.hop_latency(str(tmp_path / "r.jsonl"), [])["ok"] is None


def test_launch_order(tmp_path):
    need("launch_order", "load_deps")
    deps = write(tmp_path / "d.json", json.dumps({"nodes": {"amcl": {"needs": ["node:map_server"]}, "map_server": {}}}))
    launch = write(tmp_path / "x.launch.py", "LaunchDescription([Node(name='amcl'), "
                                             "TimerAction(period=5.0, actions=[Node(name='map_server')])])\n")
    res = extras.launch_order(launch, deps)
    assert res["ok"] is False and "LAUNCH_ORDER" in codes(res)


def test_wait_graph_finds_a_swap_deadlock(tmp_path):
    need("wait_graph.graph", "wait_edges")
    robot = lambda i, x, gx: {"id": i, "x": x, "y": 0, "goal": [gx, 0], "idle_ticks": 9, "state": "waiting"}  # noqa: E731
    path = write(tmp_path / "w.jsonl", json.dumps({"t": 3, "robots": [robot(0, 0, 1), robot(1, 1, 0)]}))
    res = extras.wait_graph(path)
    assert res["ok"] is False and codes(res) == {"WAIT_DEADLOCK"} and res["cycles"] == [[0, 1]]
    assert "no frame with t=9" in extras.wait_graph(path, t=9)["error"]


def test_energy_pibt_short_run():
    need("energy_pibt", "compare")
    res = extras.energy_pibt(robots=3, seeds=1, ticks=60)
    assert set(res["modes"]) >= {"baseline", "energy"} and res["ticks"] == 60
    assert "chargers" in extras.energy_pibt(chargers=4)["error"]
