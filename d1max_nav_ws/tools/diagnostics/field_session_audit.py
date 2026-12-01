#!/usr/bin/env python3
"""Read-only audit of recorded navigation sessions. No ROS, SDK or robot access.

Reads <sessions>/<id>/{navigator,tracker,scan}.log written by the navigation
core and prints one or more sections:

  outcomes  task results and failure reasons (navigator TaskFlow events)
  motion    per task: tracker states, zero/non-zero edges, yaw reversals, and
            what the follower was doing in the seconds before a failed task ended
  response  commanded vs measured forward speed and yaw rate (tracker 1 Hz trace)
  latency   sensing and proof age at collision-check time
  planner   SCAN wait reasons and FSM transitions per session

Usage:
  field_session_audit.py [--sessions DIR] [--last N] [--tail S] [section ...]
"""
import argparse
import collections
import json
import math
import os
import re
import statistics
from pathlib import Path

FLOW = re.compile(r'\[(\d+\.\d+)\].*?TaskFlow (\{.*\})\s*$')
TRACE = re.compile(r'\[(\d+\.\d+)\].*?ControlTrace (curve=.*)$')
FIELD = re.compile(r'(\w+)=(\[[^\]]*\]|\S*)')
ZERO = '[0.000000,0.000000,0.000000]'


def default_sessions():
    app = os.environ.get('D1MAX_APP_ROOT', str(Path.home()/'d1max/platform/d1max_ros2'))
    return Path(app)/'map_manager/data/single_floor/sessions'


def recent_sessions(root, last):
    found = [p for p in root.iterdir() if (p/'session.json').is_file() and (p/'navigator.log').is_file()]
    return sorted(found, key=lambda p: (p/'session.json').stat().st_mtime, reverse=True)[:last]


def tasks_of(session):
    tasks = collections.OrderedDict()
    for line in (session/'navigator.log').read_text(errors='replace').splitlines():
        match = FLOW.search(line)
        if not match:
            continue
        try:
            event = json.loads(match.group(2))
        except ValueError:
            continue
        stamp = float(match.group(1))
        task = tasks.setdefault(event.get('task_id', '?'), {'id': event.get('task_id', '?')})
        if event.get('event') == 'goal_accepted':
            task['start'] = stamp
            task['goal'] = event.get('goal_xyz') or []
        elif event.get('event') == 'route_committed':
            task['route'] = stamp
        elif event.get('event') == 'task_finished':
            task['end'] = stamp
            task['reason'] = event.get('reason', '')
            task['ok'] = bool(event.get('details', {}).get('success'))
    return [t for t in tasks.values() if 'start' in t and 'end' in t]


def trace_samples(session):
    samples = []
    path = session/'tracker.log'
    if not path.is_file():
        return samples
    for line in path.read_text(errors='replace').splitlines():
        match = TRACE.search(line)
        if match:
            fields = dict(FIELD.findall(match.group(2)))
            fields['t'] = float(match.group(1))
            samples.append(fields)
    return samples


def vector(text):
    try:
        return [float(v) for v in text.strip('[]').split(',')]
    except (AttributeError, ValueError):
        return []


def quantiles(values):
    values = sorted(values)
    pick = lambda p: values[min(len(values)-1, int(p*len(values)))]
    return f'n={len(values)} p50={pick(.5):.1f} p90={pick(.9):.1f} max={values[-1]:.1f}'


def outcomes(sessions, _args):
    reasons = collections.Counter()
    print('== Task outcomes')
    for session in sessions:
        tasks = tasks_of(session)
        print(f'{session.name[:8]}  tasks={len(tasks)}')
        for task in tasks:
            verdict = 'OK  ' if task['ok'] else 'FAIL'
            reasons[(verdict.strip(), task['reason'].split(':')[0])] += 1
            goal = ', '.join(f'{v:.1f}' for v in task['goal'])
            print(f"  {task['id'][-4:]:>5} {verdict} {task['end']-task['start']:6.1f}s goal=({goal}) {task['reason'][:90]}")
    print('-- summary')
    for (verdict, reason), count in reasons.most_common():
        print(f'{count:4d} {verdict:4} {reason}')


def motion(sessions, args):
    overall, before = collections.Counter(), collections.Counter()
    print('== Per-task follower states')
    for session in sessions:
        samples = trace_samples(session)
        print(f'{session.name[:8]}')
        for task in tasks_of(session):
            inside = [s for s in samples if task['start'] <= s['t'] <= task['end']]
            if not inside:
                continue
            states = collections.Counter(f"{s.get('phase')}/{s.get('reason')}" for s in inside)
            overall.update(states)

            def delta(key):
                try:
                    return int(inside[-1][key])-int(inside[0][key])
                except (KeyError, ValueError):
                    return -1
            moving = sum(1 for s in inside if s.get('command') != ZERO)
            verdict = 'OK  ' if task['ok'] else 'FAIL'
            print(f"  {task['id'][-4:]:>5} {verdict} {task['end']-task['start']:6.1f}s moving={moving}/{len(inside)} "
                  f"zero_edges={delta('zero_edges')} yaw_reversals={delta('yaw_reversals')} {task['reason'][:40]}")
            print('        ' + ', '.join(f'{k}×{v}' for k, v in states.most_common(3)))
            if not task['ok']:
                for s in inside:
                    if s['t'] >= task['end']-args.tail:
                        before[f"{s.get('phase')}/{s.get('reason')} verdict={s.get('validation_failure') or '-'}"] += 1
    print('-- all task samples by state')
    total = sum(overall.values()) or 1
    for state, count in overall.most_common(10):
        print(f'{count:6d} {100*count/total:5.1f}%  {state}')
    print(f'-- states in the last {args.tail:.0f}s before failed tasks ended')
    total = sum(before.values()) or 1
    for state, count in before.most_common(10):
        print(f'{count:6d} {100*count/total:5.1f}%  {state}')


def response(sessions, _args):
    forward, yaw = collections.defaultdict(list), collections.defaultdict(list)
    for session in sessions:
        for s in trace_samples(session):
            if s.get('phase') != 'following' or s.get('reason') != 'tracking_forward':
                continue
            command, odom_v = vector(s.get('command')), vector(s.get('body_v'))
            try:
                body_yaw, body_w = float(s['body_yaw']), float(s['body_w'])
            except (KeyError, ValueError):
                continue
            if len(command) != 3 or len(odom_v) != 2:
                continue
            # body_v is expressed in the odom frame; rotate it into the body frame.
            measured = math.cos(body_yaw)*odom_v[0]+math.sin(body_yaw)*odom_v[1]
            vx, wz = command[0], command[2]
            fbin = '<0.05' if vx < .05 else '0.05-0.15' if vx < .15 else '0.15-0.25' if vx < .25 else '>=0.25'
            forward[fbin].append((vx, measured))
            a = abs(wz)
            ybin = ('<0.03' if a < .03 else '0.03-0.06' if a < .06 else '0.06-0.10' if a < .1
                    else '0.10-0.20' if a < .2 else '0.20-0.35' if a < .35 else '>=0.35')
            yaw[ybin].append((a, abs(body_w), wz*body_w > 0))
    print('== Commanded vs measured motion (following samples)')
    print('forward bin     n  cmd m/s  measured m/s  ratio')
    for key in ('<0.05', '0.05-0.15', '0.15-0.25', '>=0.25'):
        rows = forward.get(key)
        if rows:
            c, m = statistics.median(r[0] for r in rows), statistics.median(r[1] for r in rows)
            print(f'{key:>10} {len(rows):5d}  {c:7.3f}  {m:12.3f}  {m/max(c, 1e-9):5.2f}')
    print('yaw bin       n  cmd rad/s  measured rad/s  ratio  same-sign%')
    for key in ('<0.03', '0.03-0.06', '0.06-0.10', '0.10-0.20', '0.20-0.35', '>=0.35'):
        rows = yaw.get(key)
        if rows:
            c, m = statistics.median(r[0] for r in rows), statistics.median(r[1] for r in rows)
            same = 100*sum(r[2] for r in rows)/len(rows)
            print(f'{key:>10} {len(rows):5d}  {c:9.3f}  {m:14.3f}  {m/max(c, 1e-9):5.2f}  {same:8.0f}')


def latency(sessions, _args):
    values = collections.defaultdict(list)
    for session in sessions:
        for s in trace_samples(session):
            if s.get('phase') != 'following':
                continue
            for key in ('front_ray_age_ms', 'rear_ray_age_ms', 'proof_age_ms', 'proof_body_age_ms', 'check_ms'):
                try:
                    value = float(s.get(key, 'nan'))
                except ValueError:
                    continue
                if math.isfinite(value):
                    values[key].append(value)
    print('== Sensing and proof age while following (ms)')
    for key, rows in values.items():
        if rows:
            print(f'{key:18} {quantiles(rows)}')


def planner(sessions, _args):
    print('== SCAN waits and FSM transitions')
    for session in sessions:
        path = session/'scan.log'
        if not path.is_file():
            continue
        waits, transitions = collections.Counter(), collections.Counter()
        for line in path.read_text(errors='replace').splitlines():
            match = re.search(r'Local navigation waiting for [a-z ]+: ([a-z_]+)', line)
            if match:
                waits[match.group(1)] += 1
            match = re.search(r'from ([A-Z_]+) to ([A-Z_]+)', line)
            if match:
                transitions[f'{match.group(1)}->{match.group(2)}'] += 1
        print(f'{session.name[:8]} waits: ' + ', '.join(f'{k}×{v}' for k, v in waits.most_common(5)))
        print('          fsm:   ' + ', '.join(f'{k}×{v}' for k, v in transitions.most_common(4)))


SECTIONS = {'outcomes': outcomes, 'motion': motion, 'response': response, 'latency': latency, 'planner': planner}


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('sections', nargs='*', metavar='section',
                        help='one of: ' + ', '.join(SECTIONS) + ' (default: all)')
    parser.add_argument('--sessions', type=Path, default=default_sessions())
    parser.add_argument('--last', type=int, default=15, help='newest N sessions')
    parser.add_argument('--tail', type=float, default=8., help='seconds before a failed task ended')
    args = parser.parse_args()
    unknown = [name for name in args.sections if name not in SECTIONS]
    if unknown:
        parser.error('unknown section: ' + ', '.join(unknown))
    sessions = recent_sessions(args.sessions, args.last)
    print(f'{len(sessions)} sessions from {args.sessions}')
    for name in args.sections or SECTIONS:
        SECTIONS[name](sessions, args)
        print()


if __name__ == '__main__':
    main()
