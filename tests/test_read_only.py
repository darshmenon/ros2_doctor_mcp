"""The server must stay read-only: no publishers, service or action clients, parameter writes or goal sending."""
import pathlib
import re

PKG = pathlib.Path(__file__).resolve().parent.parent / "ros2_doctor_mcp"
FORBIDDEN = ["create_publisher", ".publish(", "call_async", "create_client", "send_goal", "set_parameters",
             "ros2 service call", "ros2 topic pub", "ros2 param set", "ros2 action send_goal", "nav2_fault_inject", "armchaos"]


def test_no_actuating_calls_in_package_source():
    hits = []
    for f in PKG.glob("*.py"):
        text = f.read_text(encoding="utf-8")
        hits += [f"{f.name}: {tok}" for tok in FORBIDDEN if tok in text]
    assert not hits, hits


def test_every_registered_tool_is_documented():
    server = (PKG / "server.py").read_text(encoding="utf-8")
    names = re.findall(r"@mcp\.tool\([^)]*\)\s*\ndef (\w+)", server)
    assert len(names) >= 10
    readme = (PKG.parent / "README.md").read_text(encoding="utf-8")
    missing = [n for n in names if n not in readme]
    assert not missing, missing


def test_tools_carry_read_only_annotations():
    import asyncio
    from ros2_doctor_mcp.server import mcp
    tools = mcp._tool_manager.list_tools() if hasattr(mcp, "_tool_manager") else asyncio.run(mcp.list_tools())
    assert tools
    for t in tools:
        ann = t.annotations
        assert ann is not None, t.name
        # mcp 1.x names these camelCase, mcp 2.x snake_case
        destructive = getattr(ann, "destructiveHint", getattr(ann, "destructive_hint", None))
        read_only = getattr(ann, "readOnlyHint", getattr(ann, "read_only_hint", None))
        assert destructive is False, t.name
        assert read_only is (t.name != "learn_baseline"), t.name
