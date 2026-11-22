"""Scoreboard: inject each fault into a fake ROS graph and record whether the doctor names it.

For every scenario the expected finding code is fixed in advance. A fault scenario passes when that code is reported;
a control (no fault) passes when no ERROR or WARN is reported. The graphs are synthetic (the fake Nav2, arm and camera
used by each doctor's own integration tests), so this measures the rules on the fault patterns they model, not
real-robot recall. Needs a sourced ROS 2 and clones of the doctors next to each other.

  python3 scripts/scoreboard.py [--root ~] [--out docs/scoreboard]
"""
import argparse
import importlib.util
import json
import os
import subprocess
import sys
import time


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.path.insert(0, os.path.dirname(path))
    spec.loader.exec_module(mod)
    return mod


def nav2_scenarios(root):
    sys.path.insert(0, os.path.join(root, 'nav2_doctor'))
    t = load(os.path.join(root, 'nav2_doctor', 'test', 'test_integration.py'), 'nav2_it')
    out = []

    def add(name, expect, cfg, secs=8, args=()):
        def go():
            import re
            _, _, text = t.run(cfg, args=args, secs=secs)
            return {(m.group(1), m.group(2)) for m in re.finditer(r'^(ERROR|WARN)\s+\[([A-Z_]+)\]', text, re.M)}
        out.append(('nav2_doctor', name, expect, go))
    add('healthy, moving', None, {'cmd': 'move'})
    add('exploring, goals succeed one after another', None, {'goal': 'sequence', 'cmd': 'move'})
    add('moving during a goal', None, {'goal': 'executing', 'cmd': 'move'})
    add('all TF freezes', 'TF_FREEZE', {'stop_all_tf': 4})
    add('odom to base_link TF edge dies', 'TF_EDGE_STALE', {'stop_odom_tf': 4})
    add('odom stops', 'ODOM_STALE', {'stop_odom': 4})
    add('scan stops', 'SCAN_STALE', {'stop_scan': 4})
    add('controller_server inactive', 'NODE_INACTIVE', {'inactive': 'controller_server'})
    add('goals keep being cancelled', 'GOAL_FLAPPING', {'goal': 'flap', 'cmd': 'move'})
    add('cmd_vel zero during a goal', 'CMD_ZERO', {'goal': 'executing', 'cmd': 'zero'})
    add('nobody listens to cmd_vel', 'NO_CMD_SUBSCRIBER', {'cmd': 'move', 'subscriber': False})
    add('cmd_vel moving but odom frozen', 'CMD_NO_MOTION', {'cmd': 'move', 'frozen_odom': True}, secs=9)
    add('wrong namespace', 'TF_NONE', {'ns': 'robot1'}, args=('--ns', 'robot2'))
    return out


def classify(findings):
    return {(f['level'], f['code']) for f in findings if f['level'] in ('ERROR', 'WARN')}


def arm_scenarios(root):
    arm = os.path.join(root, 'armdoc', 'test', 'fake_arm.py')
    out = []

    def run(flags, extra=(), secs=9):
        env = dict(os.environ, ROS_DOMAIN_ID=str(180 + len(out) + len(flags)), ROS_LOCALHOST_ONLY='1',
                   PYTHONPATH=os.path.join(root, 'armdoc') + os.pathsep + os.environ.get('PYTHONPATH', ''))
        env['ROS_DOMAIN_ID'] = str(run.dom)
        run.dom += 1
        p1 = subprocess.Popen([sys.executable, arm, *flags], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            time.sleep(1.5)
            p = subprocess.run([sys.executable, '-m', 'armdoc.doctor', '--once', str(secs), '--json', *extra], env=env,
                               cwd=os.path.join(root, 'armdoc'), capture_output=True, text=True, timeout=60)
        finally:
            p1.terminate()
            p1.wait(timeout=10)
        docs = [json.loads(x) for x in p.stdout.splitlines() if x.startswith('[')]
        return classify(docs[-1]) if docs else set()
    run.dom = 190

    def add(name, expect, flags, extra=()):
        out.append(('armdoc', name, expect, lambda: run(flags, extra)))
    add('healthy arm', None, [])
    add('joint_states freeze', 'JOINT_STATES_STALE', ['--freeze'])
    add('arm controller inactive', 'CTRL_INACTIVE', ['--inactive'])
    add('trajectory executing but joints do not move', 'TRAJ_STALLED', ['--stall'])
    add('move_group without a planning scene', 'NO_PLANNING_SCENE', ['--moveit', '--no-scene'], ['--moveit'])
    add('MoveIt goal aborted', 'MOVEIT_PLAN_FAILED', ['--moveit', '--plan-fail'], ['--moveit'])
    add('move_group logs an unreachable controller action', 'LOG_ACTION_NOT_CONNECTED',
        ['--log', 'Action client not connected to action server: arm_controller/follow_joint_trajectory'])
    return out


def percept_scenarios(root):
    sys.path.insert(0, os.path.join(root, 'percept_doctor'))
    t = load(os.path.join(root, 'percept_doctor', 'test', 'test_integration.py'), 'percept_it')
    out = []

    def add(name, expect, cam, watch=8.0, extra=()):
        def go():
            rc, found = t.run(cam, watch=watch, extra=list(extra))
            return {(lv, c) for c, lv in found.items() if lv in ('ERROR', 'WARN')}
        out.append(('percept_doctor', name, expect, go))
    add('healthy camera', None, [], extra=['--grace', '2'])
    add('very dark image', 'IMAGE_DARK', ['--dark'])
    add('pixels frozen, real clock', 'IMAGE_FROZEN', ['--frozen'], watch=9.0)
    add('pixels frozen, sim clock', 'IMAGE_STATIC', ['--frozen', '--sim'], watch=9.0)
    add('camera stops', 'STREAM_STALE', ['--stop-after', '5'], watch=10.0)
    add('no camera_info', 'NO_CAMERA_INFO', ['--no-info'], extra=['--grace', '2'])
    add('mostly invalid depth', 'DEPTH_POOR', ['--depth'])
    add('nothing on the namespace', 'NO_SENSORS', [], extra=['--ns', 'nothing_here', '--grace', '2'])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=os.path.expanduser('~'))
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'docs', 'scoreboard'))
    ap.add_argument('--only', default='', help='comma list of doctors to run')
    a = ap.parse_args()
    only = set(filter(None, a.only.split(',')))
    scen = []
    for fn in (nav2_scenarios, arm_scenarios, percept_scenarios):
        scen += fn(a.root)
    rows = []
    for doctor, name, expect, go in scen:
        if only and doctor not in only:
            continue
        got = go()
        codes = sorted(c for _, c in got)
        ok = (not got) if expect is None else (expect in {c for _, c in got})
        extra = [c for c in codes if c != expect]
        rows.append(dict(doctor=doctor, scenario=name, expected=expect, reported=codes, passed=ok, other=extra))
        print(f"{'PASS' if ok else 'FAIL'}  {doctor:<15} {name:<50} expected={expect} reported={codes}", flush=True)
    faults = [r for r in rows if r['expected']]
    controls = [r for r in rows if not r['expected']]
    summary = dict(faults=len(faults), detected=sum(r['passed'] for r in faults), controls=len(controls),
                   controls_clean=sum(r['passed'] for r in controls),
                   extra_findings=sum(1 for r in faults if r['passed'] and r['other']))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out + '.json', 'w') as f:
        json.dump(dict(summary=summary, rows=rows), f, indent=1)
    md = ['# Fault scoreboard', '',
          f"{summary['detected']} of {summary['faults']} injected faults were named by the doctor that owns them; "
          f"{summary['controls_clean']} of {summary['controls']} healthy controls stayed free of errors and warnings.", '',
          'Synthetic graphs (the fake Nav2, arm and camera from each doctor\'s integration tests): this measures the rules on '
          'the fault patterns they model, not recall on a real robot.', '',
          '| Doctor | Scenario | Expected | Reported | Result |', '|---|---|---|---|---|']
    for r in rows:
        md.append(f"| {r['doctor']} | {r['scenario']} | {'`' + r['expected'] + '`' if r['expected'] else 'nothing (control)'} | "
                  f"{', '.join('`' + c + '`' for c in r['reported']) or 'nothing'} | {'pass' if r['passed'] else '**FAIL**'} |")
    with open(a.out + '.md', 'w') as f:
        f.write('\n'.join(md) + '\n')
    print(json.dumps(summary))
    return 0 if summary['detected'] == summary['faults'] and summary['controls_clean'] == summary['controls'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
