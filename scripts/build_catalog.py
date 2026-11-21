"""Regenerate ros2_doctor_mcp/codes.json from each doctor's HINTS table. Run with the doctors importable (e.g. PYTHONPATH of the clones)."""
import importlib
import json
import os

SOURCES = [('nav2_doctor', 'nav2_doctor.doctor', 'diagnose_nav2'), ('armdoc', 'armdoc.core', 'diagnose_arm'),
           ('slam_doctor', 'slam_doctor.core', 'diagnose_slam'), ('percept_doctor', 'percept_doctor.core', 'diagnose_perception')]
out = {}
for tool, module, mcp_tool in SOURCES:
    for code, hint in importlib.import_module(module).HINTS.items():
        out.setdefault(code, []).append({'doctor': tool, 'mcp_tool': mcp_tool, 'next_step': hint})
path = os.path.join(os.path.dirname(__file__), '..', 'ros2_doctor_mcp', 'codes.json')
with open(path, 'w') as f:
    json.dump(dict(sorted(out.items())), f, indent=1)
print(f'{len(out)} codes -> {path}')
