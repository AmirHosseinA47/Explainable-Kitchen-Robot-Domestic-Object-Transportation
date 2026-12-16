#!/usr/bin/env python3
"""Acceptance tests of "breakfast for 1 to 4 people": what each test runs (variant, answers), what it
expects, the checks of a finished run and the report. run_acceptance.sh runs the tests with it.

    acceptance_check.py list                 # the test names
    acceptance_check.py repeat AT11          # for a repeat test: prints "<test it repeats> <times>"
    acceptance_check.py plan AT3 DIR         # writes DIR/answers.yaml; prints "<variant> <answers file>"
    acceptance_check.py poses FILE           # every object's pose (skill object_pose) -> FILE (JSON)
    acceptance_check.py check AT3 DIR        # checks the run in DIR -> DIR/result.json; prints the verdict
    acceptance_check.py check AT11 DIR       # checks DIR/run_1, DIR/run_2 and compares them
    acceptance_check.py report DIR           # the two tables from DIR/*/result.json

A test folder (DIR) holds what run_acceptance.sh collects: answers.yaml, launch.log (the simulation's
output) and launch_lines (its length when the run ended), the runner's breakfast_<time>.jsonl and
runner.out, and poses.json (every object's pose after the run; null for one that is not in the scene).
A repeat test (AT11) runs another test several times, each run in DIR/run_<n> as above; its check
checks every run as that test and compares them: the steps (step, path, skill, params, expected),
the events (rule, leaf, facts) and the questions with their answers must be the same in every run,
in the same order, leaving out times, positions, solving times and file paths (IGNORED). The
comparison goes to DIR/comparison.txt, the verdict to DIR/result.json.

Every test checks: the run ended as expected (SUCCESS, or ENDED by the rule); the events are the
expected ones, in order (the rules, and the status events PLAN when the plan is carried out and REPLAN
when it is made again); every event has its rule and the taxonomy leaf of that rule (PLAN and REPLAN:
level status and no leaf); each event comes before the question that follows it (R2 before Q2, D2
before Q5, R7a/R7b before Q3, D1 before Q4); PLAN and REPLAN carry the facts an explanation needs; the
questions asked are the expected ones, in order; the objects on the island (from their poses after the
run and from the log's place results) are the expected ones; the log has no gap longer than 60 s
without a step, skill answer or event. Some tests check more: facts of an event (the problem kind,
how many people it affects and their seats; a replan's reason and what it dropped), the expired item
on the counter's set_aside spot (AT7), the charge between D2 and the first item (AT8), the dropped
item still where it fell (AT10), the perishables taken out only after every other item is on the
island and the places inspected in the planner's order (AT12).
Watched values (second table, not checked): the largest stop distance from the island standing pose,
the set_aside placement (distance from the robot centre, error), the lowest battery level, the skills
that needed a retry (the tree called a failed skill again, or the skill repeated a step inside: its
result's `retries`), Nav2 resets (a lifecycle manager lost a heartbeat, launch.log), log timestamps
going backwards (the .jsonl's t, the events' simulation time, and per process in launch.log, wall
clock), in AT10 the dropped object's pose right after the drop and at the end, each plan's solving
time (make_plan, by purpose) and the run time.
"""
import glob
import json
import math
import os
import re
import sys

import yaml

MAX_GAP_S = 60.0           # longest time without a step, skill answer or event in the log
SPOT_TOLERANCE = 0.05      # m; an object is at a spot within this (as CheckObjectAt)
STAY_TOLERANCE = 0.02      # m; the dropped object is where it fell within this
ON_SURFACE = 0.15          # m; an object stands on a surface if its centre is at most this above the top
CLOCK_STEP = 0.5           # s; a timestamp this much earlier than the one before it in the same process
# Keys left out when the runs of a repeat test are compared: times, positions, the planner's solving times and
# the paths of its files (a folder per start of the skills server) differ from run to run.
IGNORED = {'t', 'time', 'time_s', 'waited_s', 'x', 'y', 'z', 'position', 'pose', 'robot', 'relative', 'solve_time_s',
           'files'}

# The taxonomy leaf of each rule (README, "Explanation events").
LEAVES = {
    'R1': 'context-aware: autonomous action',
    'R2': 'context-aware: suggestion',
    'R3': 'confirmation',
    'R4': 'confirmation',
    'R5': 'confirmation',
    'R6': 'disobedience: contextual condition',
    'R7a': 'failure: user fault',
    'R7b': 'failure: system error',
    'D1': 'disobedience: contextual condition',
    'D2': 'disobedience: system condition',
}
STATUS = ('PLAN', 'REPLAN')   # status events: level status, no taxonomy leaf
# The question that follows an event of these rules.
FOLLOWS = {'R2': 'Q2', 'D2': 'Q5', 'R7a': 'Q3', 'R7b': 'Q3', 'D1': 'Q4'}
# The facts PLAN and REPLAN must carry (kitchen_monitor.py); None is allowed only for the ones in brackets.
STATUS_FACTS = {
    'PLAN': ['people', 'cereal', 'seats', 'inspection', 'serving', 'items', 'cost', 'engine', 'solve_time_s',
             'conditions', 'perishables', 'left_out', 'cost_without_perishables_last', 'perishables_last_costs'],
    'REPLAN': ['reason', 'why', 'lost', 'dropped', 'dependents', 'items', 'serving', 'cost', '(engine)',
               'solve_time_s', 'conditions'],
}

CEREAL_FOR_TWO = ['bowl', 'bowl_2', 'milk', 'breakfast_cereal']
BREAKFAST_2 = ['bread', 'cheese', 'plate_1', 'plate_2', 'orange_juice', 'glass_1', 'glass_2']
TWO_MISSING_MILK = {'kind': 'meal_missing', 'affected': 2, 'seats': ['seat_a', 'seat_b']}
ONE_SHORT_OF_BOWLS = {'kind': 'not_enough', 'affected': 1, 'seats': ['seat_c']}

# test: scene variant, answers (question id -> answer, "silence": none), and what is expected: the
# events (rules and status events, in order), the questions asked (in order), the objects on the island,
# how the run ends (SUCCESS or the rule EndRun records); facts: {rule: {fact: value}} that the first event
# of that rule must carry; set_aside: the object on the counter's set_aside spot; charge: a charge between
# D2 and the first item; stays: the object dropped on the way stays there; perishables_last: no
# perishable taken out before every other item is on the island; inspection_order: the places inspected
# in the order of the planner's tours (and as PLAN gives it).
# A repeat test runs another test (`repeat`) `times` times and compares the runs (check_repeat).
TESTS = {
    'AT1': {'variant': 'V0', 'answers': {'Q0': '2', 'Q1': '2'}, 'events': ['PLAN'], 'questions': ['Q0', 'Q1'],
            'island': CEREAL_FOR_TWO, 'end': 'SUCCESS'},
    'AT2': {'variant': 'V1', 'answers': {'Q0': '2', 'Q1': '0'}, 'events': ['R1', 'PLAN'], 'questions': ['Q0', 'Q1'],
            'island': ['bread', 'cheese', 'plate_1', 'plate_2'], 'end': 'SUCCESS'},
    'AT3': {'variant': 'V2', 'answers': {'Q0': '2', 'Q1': '2', 'Q2': 'yes'}, 'events': ['R2', 'R3', 'PLAN'],
            'questions': ['Q0', 'Q1', 'Q2'], 'island': BREAKFAST_2, 'facts': {'R2': TWO_MISSING_MILK},
            'end': 'SUCCESS'},
    'AT4': {'variant': 'V2', 'answers': {'Q0': '2', 'Q1': '2', 'Q2': 'no'}, 'events': ['R2', 'R4'],
            'questions': ['Q0', 'Q1', 'Q2'], 'island': [], 'facts': {'R2': TWO_MISSING_MILK, 'R4': TWO_MISSING_MILK},
            'end': 'rule R4'},
    'AT5': {'variant': 'V3', 'answers': {'Q0': '2', 'Q1': '2', 'Q2': 'silence'}, 'events': ['R2', 'R5'],
            'questions': ['Q0', 'Q1', 'Q2', 'Q2'], 'island': [], 'end': 'rule R5'},
    'AT6': {'variant': 'V4', 'answers': {'Q0': '2', 'Q1': '2'}, 'events': ['R6'], 'questions': ['Q0', 'Q1'],
            'island': [], 'facts': {'R6': TWO_MISSING_MILK}, 'end': 'rule R6'},
    'AT7': {'variant': 'V5', 'answers': {'Q0': '2', 'Q1': '2', 'Q2': 'yes', 'Q4': 'set'},
            'events': ['R2', 'R3', 'PLAN', 'D1', 'REPLAN'], 'questions': ['Q0', 'Q1', 'Q2', 'Q4'],
            'island': [o for o in BREAKFAST_2 if o != 'cheese'], 'set_aside': 'cheese',
            'facts': {'REPLAN': {'reason': 'D1', 'lost': ['cheese'], 'dropped': ['cheese']}}, 'end': 'SUCCESS'},
    'AT8': {'variant': 'V6', 'answers': {'Q0': '2', 'Q1': '0', 'Q5': 'charge'}, 'events': ['D2', 'PLAN'],
            'questions': ['Q0', 'Q1', 'Q5'], 'island': BREAKFAST_2, 'charge': True, 'end': 'SUCCESS'},
    'AT9': {'variant': 'V7', 'answers': {'Q0': '2', 'Q1': '2', 'Q3': 'yes'}, 'events': ['PLAN', 'R7a', 'REPLAN'],
            'questions': ['Q0', 'Q1', 'Q3'], 'island': ['bowl', 'bowl_2', 'milk'],
            'facts': {'REPLAN': {'reason': 'R7a', 'lost': ['breakfast_cereal'], 'dropped': ['breakfast_cereal']}},
            'end': 'SUCCESS'},
    'AT10': {'variant': 'V8', 'answers': {'Q0': '2', 'Q1': '2', 'Q3': 'yes'}, 'events': ['PLAN', 'R7b', 'REPLAN'],
             'questions': ['Q0', 'Q1', 'Q3'], 'island': ['bowl', 'bowl_2', 'breakfast_cereal'], 'stays': 'milk',
             'facts': {'REPLAN': {'reason': 'R7b', 'lost': ['milk'], 'dropped': ['milk']}}, 'end': 'SUCCESS'},
    'AT11': {'repeat': 'AT3', 'times': 2},
    'AT12': {'variant': 'V0', 'answers': {'Q0': '4', 'Q1': '2'}, 'events': ['PLAN'], 'questions': ['Q0', 'Q1'],
             'island': CEREAL_FOR_TWO + BREAKFAST_2, 'perishables_last': True, 'inspection_order': True,
             'end': 'SUCCESS'},
    'AT13': {'variant': 'V9', 'answers': {'Q0': '3', 'Q1': '3', 'Q2': 'yes'}, 'events': ['R2', 'R3', 'PLAN'],
             'questions': ['Q0', 'Q1', 'Q2'],
             'island': CEREAL_FOR_TWO + ['bread', 'cheese', 'orange_juice', 'plate_1', 'glass_1'],
             'facts': {'R2': ONE_SHORT_OF_BOWLS}, 'end': 'SUCCESS'},
    'AT14': {'variant': 'V9', 'answers': {'Q0': '3', 'Q1': '3', 'Q2': 'no'}, 'events': ['R2', 'R4', 'PLAN'],
             'questions': ['Q0', 'Q1', 'Q2'], 'island': CEREAL_FOR_TWO,
             'facts': {'R2': ONE_SHORT_OF_BOWLS, 'R4': ONE_SHORT_OF_BOWLS}, 'end': 'SUCCESS'},
}

# Short names for the tables, in the order the island column lists them.
SHORT = {'milk': 'milk', 'breakfast_cereal': 'cereal', 'bowl': 'bowl', 'bread': 'bread', 'cheese': 'cheese',
         'plate': 'plate', 'orange_juice': 'juice', 'glass': 'glass'}


def config_file(name):
    """A file of config/: next to the scripts in the source tree, or in the installed share folder."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', name)
    if not os.path.exists(path):
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('kitchen_gazebo'), 'config', name)
    return path


def load_scene():
    with open(config_file('scene.yaml')) as f:
        return yaml.safe_load(f)


def surface_box(link):
    """x0, y0, x1, y1 of a kitchen part (config/kitchen_footprints.json)."""
    with open(config_file('kitchen_footprints.json')) as f:
        part = next(p for p in json.load(f) if p['link'] == link)
    return part['min'][0], part['min'][1], part['max'][0], part['max'][1]


# ---------------------------------------------------------------------- plan, poses
def plan(test, folder):
    spec = TESTS[test]
    os.makedirs(folder, exist_ok=True)
    answers = os.path.join(folder, 'answers.yaml')
    with open(answers, 'w') as f:
        yaml.safe_dump(spec['answers'], f, default_flow_style=False)
    print(spec['variant'], answers)


def poses(path, timeout=10.0):
    """Every object's centre after the run, from the skills server (skill object_pose); null for an
    object that is not in the scene."""
    import rclpy
    from kitchen_interfaces.srv import Skill
    rclpy.init()
    node = rclpy.create_node('acceptance_check')
    client = node.create_client(Skill, '/kitchen_skills/execute')
    out = {}
    if not client.wait_for_service(timeout_sec=timeout):
        print('the skills server (/kitchen_skills/execute) does not answer', file=sys.stderr)
    else:
        for name in load_scene()['objects']:
            future = client.call_async(Skill.Request(skill='object_pose', params_json=json.dumps({'object': name})))
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            answer = future.result()
            out[name] = json.loads(answer.result_json) if answer is not None and answer.success else None
    node.destroy_node()
    rclpy.try_shutdown()
    with open(path, 'w') as f:
        json.dump(out, f, indent=1)
    print(f'{sum(p is not None for p in out.values())} of {len(out)} objects in the scene -> {path}')
    return 0 if out else 1


# ---------------------------------------------------------------------- check
def read_log(folder):
    """The newest breakfast .jsonl in the folder: (path, entries)."""
    runs = sorted(glob.glob(os.path.join(folder, 'breakfast_*.jsonl')))
    if not runs:
        return None, []
    entries = []
    with open(runs[-1]) as f:
        for line in f:
            if line.strip():
                try:
                    entries.append(json.loads(line))
                except ValueError:
                    entries.append({'event': 'unreadable', 'text': line.strip()[:200]})
    return runs[-1], entries


def read_launch_log(folder):
    """launch.log up to the end of the run (launch_lines), without colour codes; None if missing."""
    path = os.path.join(folder, 'launch.log')
    if not os.path.exists(path):
        return None
    with open(path, errors='replace') as f:
        lines = [re.sub(r'\x1b\[[0-9;]*m', '', line.rstrip('\n')) for line in f]
    try:
        with open(os.path.join(folder, 'launch_lines')) as f:
            lines = lines[:int(f.read().split()[0])]
    except (OSError, ValueError, IndexError):
        pass
    return lines


def nav2_resets(lines):
    """Heartbeats Nav2's lifecycle managers lost (each resets the stack) and how often the navigation
    nodes were activated again after the first time."""
    lost = [line for line in lines if 'Have not received a heartbeat' in line or 'CRITICAL FAILURE' in line]
    active = sum('lifecycle_manager_navigation]: Managed nodes are active' in line for line in lines)
    return {'heartbeats_lost': len(lost), 'reactivated': max(0, active - 1), 'reset': bool(lost) or active > 1,
            'lines': lost[:5]}


def clock_steps(lines):
    """Per process in launch.log: times its wall-clock timestamp went back by more than CLOCK_STEP."""
    last, steps = {}, []
    for line in lines:
        m = re.match(r'^\[([^\]]+)\] \[[A-Z]+\] \[(\d+\.\d+)\]', line)
        if not m:
            continue
        proc, stamp = m.group(1), float(m.group(2))
        if proc in last and stamp < last[proc] - CLOCK_STEP:
            steps.append(round(last[proc] - stamp, 2))
        last[proc] = max(stamp, last.get(proc, stamp))
    return steps


def on_surface(pose, box, top):
    return (pose is not None and box[0] <= pose['x'] <= box[2] and box[1] <= pose['y'] <= box[3]
            and top < pose['z'] < top + ON_SURFACE)


def check(test, folder, quiet=False):
    spec, scene = TESTS[test], load_scene()
    jsonl, log = read_log(folder)
    try:
        with open(os.path.join(folder, 'poses.json')) as f:
            final = json.load(f) or None
    except (OSError, ValueError):
        final = None
    checks = []

    def add(name, ok, detail):
        checks.append({'check': name, 'ok': bool(ok), 'detail': detail})

    skills = [(i, e) for i, e in enumerate(log) if e.get('event') == 'skill']
    events = [(i, e) for i, e in enumerate(log) if e.get('event') == 'explanation']
    asks = [(i, e['params'].get('question_id')) for i, e in enumerate(log)
            if e.get('event') == 'step' and e.get('skill') == 'ask']
    end = next((e for e in log if e.get('event') == 'end'), None)

    # How the run ended.
    got = None if end is None else (end.get('end_rule') or end.get('result'))
    add('result', got == spec['end'], f'{got or "no end in the log" if jsonl else "no .jsonl log"} '
                                      f'(expected {spec["end"]})')
    # The events, in order; each with its rule and leaf (status events: none); each before the question that
    # follows it.
    rules = [e.get('rule') for _, e in events]
    add('events', rules == spec['events'], f'{", ".join(rules) or "none"} (expected {", ".join(spec["events"]) or "none"})')
    bad = [f'{e.get("event_id")}: rule {e.get("rule")!r}, level {e.get("level")!r}, leaf {e.get("taxonomy_leaf")!r}'
           for _, e in events
           if not (e.get('rule') in STATUS and e.get('level') == 'status' and e.get('taxonomy_leaf') is None)
           and not (e.get('rule') in LEAVES and e.get('level') == 'explanation'
                    and e.get('taxonomy_leaf') == LEAVES[e['rule']])]
    add('rule and leaf', not bad, '; '.join(bad) or f'{len(events)} event(s), each with its rule and leaf'
                                                    + (' (PLAN, REPLAN: status, no leaf)' if set(rules) & set(STATUS) else ''))
    # PLAN and REPLAN carry what an explanation of the plan needs; PLAN also what "perishables last" costs.
    missing = []
    for _, e in events:
        facts = e.get('facts') or {}
        for key in STATUS_FACTS.get(e.get('rule'), []):
            name = key.strip('()')
            if name not in facts or (facts[name] is None and name == key):
                missing.append(f'{e.get("event_id")} {e["rule"]}: {name}')
        if e.get('rule') == 'PLAN' and isinstance(facts.get('cost_without_perishables_last'), (int, float)) \
                and not facts['cost_without_perishables_last'] <= facts.get('cost', 0):
            missing.append(f'{e.get("event_id")} PLAN: cheaper with perishables last than without')
    if set(rules) & set(STATUS):
        add('plan facts', not missing, '; '.join(missing) or ', '.join(
            f'{e["rule"]}: {len((e.get("facts") or {}).get("serving") or [])} serving actions, cost '
            f'{(e.get("facts") or {}).get("cost")} cm' + (f' ({e["facts"]["perishables_last_costs"]} cm for perishables '
                                                          f'last)' if e['rule'] == 'PLAN' else '')
            for _, e in events if e.get('rule') in STATUS))
    for rule, wanted in spec.get('facts', {}).items():
        first = next((e.get('facts') or {} for _, e in events if e.get('rule') == rule), None)
        wrong = ([f'{k} {first.get(k)!r} (expected {v!r})' for k, v in wanted.items() if first.get(k) != v]
                 if first is not None else [f'no {rule} event'])
        add(f'{rule} facts', not wrong, '; '.join(wrong) or ', '.join(f'{k} {v}' for k, v in wanted.items()))
    late = []
    for i, e in events:
        if e.get('rule') in FOLLOWS:
            following = next((q for j, q in asks if j > i), None)
            if following != FOLLOWS[e['rule']]:
                late.append(f'{e.get("event_id")} {e["rule"]}: the next question is {following or "none"}, '
                            f'not {FOLLOWS[e["rule"]]}')
    add('event before question', not late, '; '.join(late) or 'yes')
    questions = [q for _, q in asks]
    add('questions', questions == spec['questions'],
        f'{", ".join(questions) or "none"} (expected {", ".join(spec["questions"])})')
    # The island: from the objects' poses after the run, and from the log (set down there, not taken away).
    box, top = surface_box('kitchen_island_surface'), float(scene['surfaces']['island'])
    island = sorted(o for o, p in (final or {}).items() if on_surface(p, box, top))
    placed = set()
    for _, e in skills:
        if e.get('success') and e.get('skill') == 'place' and (e.get('result') or {}).get('surface') == 'island':
            placed.add(e['params'].get('object'))
        elif e.get('success') and e.get('skill') == 'pick':
            placed.discard(e['params'].get('object'))
    expected = sorted(spec['island'])
    add('island', final is not None and island == expected and sorted(placed) == expected,
        f'after the run: {", ".join(island) or "nothing"}; set down by the log: {", ".join(sorted(placed)) or "nothing"}'
        f' (expected {", ".join(expected) or "nothing"})' if final is not None else 'no object poses after the run')
    # No gap longer than MAX_GAP_S between steps, skill answers and events.
    times = [e['t'] for e in log if e.get('event') != 'status' and isinstance(e.get('t'), (int, float))]
    gap, after = max(((b - a, a) for a, b in zip(times, times[1:])), default=(0.0, 0.0))
    add(f'no gap > {MAX_GAP_S:.0f} s', bool(times) and gap <= MAX_GAP_S, f'longest {gap:.1f} s (after t = {after:.1f} s)')

    if spec.get('set_aside'):
        name = spec['set_aside']
        sx, sy = scene['counter_spots']['set_aside']
        put = [e for _, e in skills if e.get('skill') == 'place' and e.get('params', {}).get('spot') == 'set_aside']
        p = (final or {}).get(name)
        off = math.dist((p['x'], p['y']), (sx, sy)) if p else None
        ok = (bool(put) and put[-1].get('success') and put[-1]['params'].get('object') == name and off is not None
              and off <= SPOT_TOLERANCE and on_surface(p, (sx - 1, sy - 1, sx + 1, sy + 1), float(scene['surfaces']['counter'])))
        add(f'{name} on set_aside', ok, f'{off * 100:.1f} cm from the set_aside spot' if off is not None
            else f'the {name} is not in the scene' if final is not None else 'no object poses after the run')
    if spec.get('charge'):
        d2 = next((i for i, e in events if e.get('rule') == 'D2'), None)
        q5 = next((i for i, e in skills if e.get('skill') == 'ask' and (e.get('result') or {}).get('question_id') == 'Q5'), None)
        charged = next((i for i, e in skills if e.get('skill') == 'charge' and e.get('success')), None)
        first = next((i for i, e in skills if e.get('skill') == 'take_out'), None)
        order = [('D2', d2), ('Q5 answered', q5), ('charged', charged), ('first take_out', first)]
        ok = all(i is not None for _, i in order) and d2 < q5 < charged < first
        add('D2, then the charge, then the items', ok,
            ', '.join(f'{n} at line {i + 1}' if i is not None else f'no {n}' for n, i in order))
    dropped = None
    if spec.get('stays'):
        name = spec['stays']
        dropped = next((e['result'] for _, e in skills if e.get('skill') == 'navigate' and not e.get('success')
                        and (e.get('result') or {}).get('reason') == 'dropped'
                        and e['result'].get('object') == name), None)
        p = (final or {}).get(name)
        moved = (math.dist(dropped['position'], (p['x'], p['y'], p['z']))
                 if dropped and dropped.get('position') and p else None)
        add(f'{name} stays where it fell', moved is not None and moved <= STAY_TOLERANCE,
            f'{moved * 100:.1f} cm from where it lay after the drop' if moved is not None
            else 'no drop in the log' if not dropped else f'the {name} is not in the scene after the run')
    if spec.get('perishables_last'):
        perishable = set(scene['facts'].get('expiry', {}))
        taken = [(i, e['params'].get('object')) for i, e in skills if e.get('skill') == 'take_out' and e.get('success')]
        set_down = [(i, e['params'].get('object')) for i, e in skills if e.get('skill') == 'place' and e.get('success')
                    and (e.get('result') or {}).get('surface') == 'island']
        first = next((i for i, o in taken if o in perishable), None)
        last = max((i for i, o in set_down if o not in perishable), default=None)
        order = [o for _, o in taken]
        add('perishables last', first is not None and last is not None and last < first,
            f'taken out: {", ".join(order) or "nothing"}; the last other item set down at line '
            f'{last + 1 if last is not None else "-"}, the first perishable taken out at line '
            f'{first + 1 if first is not None else "-"}')
    if spec.get('inspection_order'):
        tours = []   # the planner's tours the tree carries out: battery plan (after a charge: inspection), checks
        for _, e in skills:
            r = e.get('result') or {}
            if e.get('skill') == 'make_plan' and e.get('success') and r.get('purpose') in ('battery', 'inspection', 'check'):
                tour = [a.get('place') for a in r.get('actions', [])[:(r.get('inspection') or {}).get('actions', 0)]
                        if a.get('action') == 'inspect']
                tours = tour if r['purpose'] != 'check' else tours + [p for p in tour if p not in tours]
        inspected = [e['params'].get('place') for _, e in skills if e.get('skill') == 'inspect' and e.get('success')]
        plan = next((e.get('facts') or {} for _, e in events if e.get('rule') == 'PLAN'), {})
        add("the planner's inspection order", bool(inspected) and inspected == tours == plan.get('inspection'),
            f'inspected: {", ".join(inspected) or "nothing"}; planned: {", ".join(tours) or "nothing"}; '
            f'PLAN: {", ".join(plan.get("inspection") or []) or "nothing"}')

    # Watched values.
    watched = {}
    stops = [e['result']['error_m'] for _, e in skills if e.get('skill') == 'navigate' and e.get('success')
             and e.get('params', {}).get('to') == 'island' and isinstance((e.get('result') or {}).get('error_m'), (int, float))]
    watched['island_stop_max_m'] = max(stops) if stops else None
    watched['island_stops'] = len(stops)
    put = [e for _, e in skills if e.get('skill') == 'place' and e.get('params', {}).get('spot') == 'set_aside'
           and e.get('success')]
    watched['set_aside'] = ({'distance_m': put[-1]['result'].get('distance_m'), 'error_m': put[-1]['result'].get('error_m')}
                            if put else None)
    levels = []
    for _, e in skills:
        r = e.get('result') or {}
        for key in ('battery', 'arrived_with') + (('level',) if e.get('skill') == 'battery' else ()):
            if isinstance(r.get(key), (int, float)):
                levels.append(r[key])
    watched['battery_min'] = min(levels) if levels else None
    retries = []   # one entry per skill call that needed a retry
    for k, (i, e) in enumerate(skills):
        r = e.get('result') or {}
        notes = list(r.get('retries', []))
        if not e.get('success') and not r.get('reason') and e.get('skill') not in ('ask', 'decision', 'end_run'):
            again = next((x for _, x in skills[k + 1:] if x.get('skill') == e.get('skill')), None)
            if again is not None and again.get('success'):
                notes.append(f'failed, the tree called it again ({again.get("node")}) and it succeeded')
        if notes:
            retries.append(f'{e.get("skill")} ({e.get("node")}): ' + ', '.join(notes))
    watched['retries'] = retries
    lines = read_launch_log(folder)
    watched['nav2'] = nav2_resets(lines) if lines is not None else None
    t_all = [e['t'] for e in log if isinstance(e.get('t'), (int, float))]
    sim = [e['time'] for _, e in events if isinstance(e.get('time'), (int, float))]
    watched['backwards'] = {'jsonl_t': sum(b < a for a, b in zip(t_all, t_all[1:])),
                            'event_time': sum(b < a for a, b in zip(sim, sim[1:])),
                            'launch_log': clock_steps(lines) if lines is not None else None}
    if spec.get('stays'):
        p = (final or {}).get(spec['stays'])
        watched['dropped'] = {'object': spec['stays'], 'after_drop': (dropped or {}).get('position'),
                              'at_end': [p['x'], p['y'], p['z']] if p else None}
    watched['plans'] = [[(e.get('result') or {}).get('purpose') or '?', (e.get('result') or {}).get('solve_time_s')]
                        for _, e in skills if e.get('skill') == 'make_plan' and e.get('success')]
    watched['run_time_s'] = end.get('t') if end else None
    result = {'test': test, 'variant': spec['variant'], 'answers': spec['answers'],
              'pass': all(c['ok'] for c in checks), 'checks': checks, 'events': rules, 'island': island,
              'run_time_s': end.get('t') if end else None, 'jsonl': jsonl,
              'launch_log': os.path.join(folder, 'launch.log'), 'watched': watched}
    with open(os.path.join(folder, 'result.json'), 'w') as f:
        json.dump(result, f, indent=1)
    if not quiet:
        print(f'{test}: {"PASS" if result["pass"] else "FAIL"}')
        for c in checks:
            print(f'  {"ok  " if c["ok"] else "FAIL"} {c["check"]}: {c["detail"]}')
    return 0 if result['pass'] else 1


# ---------------------------------------------------------------------- repeat (AT11)
def without_ignored(value):
    """`value` without the IGNORED keys (times, positions), at every depth."""
    if isinstance(value, dict):
        return {k: without_ignored(v) for k, v in value.items() if k not in IGNORED}
    if isinstance(value, list):
        return [without_ignored(v) for v in value]
    return value


def run_record(log):
    """What a repeated run must do the same, in order: the steps, the events and the questions with
    their answers, without times, positions, solving times and file paths."""
    def pick(entry, keys):
        return without_ignored({k: entry.get(k) for k in keys})
    return {
        'steps': [pick(e, ('step', 'path', 'skill', 'params', 'expected')) for e in log if e.get('event') == 'step'],
        'events': [pick(e, ('rule', 'taxonomy_leaf', 'facts')) for e in log if e.get('event') == 'explanation'],
        'questions': [pick(e.get('result') or {}, ('question_id', 'text', 'answer', 'answered')) for e in log
                      if e.get('event') == 'skill' and e.get('skill') == 'ask'],
    }


def record_text(part, item):
    """One step, event or question of run_record in one line."""
    if part == 'steps':
        return f'{item["path"]}: {item["skill"]} {json.dumps(item["params"])} expects {json.dumps(item["expected"])}'
    if part == 'events':
        return f'{item["rule"]} ({item["taxonomy_leaf"]}) {json.dumps(item["facts"], sort_keys=True)}'
    answer = item['answer'] if item['answered'] else '(no answer)'
    return f'{item["question_id"]} "{item["text"]}" -> {answer}'


def check_repeat(test, folder):
    """A repeat test: checks every run (DIR/run_<n>) as the test it repeats, and compares the runs'
    steps, events and questions with run 1 (comparison.txt)."""
    spec = TESTS[test]
    base = spec['repeat']
    runs = [os.path.join(folder, f'run_{n}') for n in range(1, spec['times'] + 1)]
    checks, results, records = [], [], []

    def add(name, ok, detail):
        checks.append({'check': name, 'ok': bool(ok), 'detail': detail})

    for run in runs:
        name = os.path.basename(run)
        if not os.path.isdir(run):
            add(f'{name} {base}', False, f'no folder {run}')
            records.append(None)
            continue
        check(base, run, quiet=True)
        with open(os.path.join(run, 'result.json')) as f:
            r = json.load(f)
        results.append(r)
        records.append(run_record(read_log(run)[1]) if r['jsonl'] else None)
        failed = [c['check'] for c in r['checks'] if not c['ok']]
        time_text = f'{r["run_time_s"]:.0f} s' if r['run_time_s'] is not None else 'no end in the log'
        add(f'{name} {base}', not failed, f'pass ({time_text})' if not failed else 'fails: ' + ', '.join(failed))

    lines = [f'{test}: {base} run {len(runs)} times; compared without {", ".join(sorted(IGNORED))}']
    first = records[0]
    for part in ('steps', 'events', 'questions'):
        lines.append(f'\n{part} (' + ', '.join(f'run_{n}: {len(r[part]) if r else "no log"}'
                                               for n, r in enumerate(records, 1)) + ')')
        if first is None:
            add(f'{part} the same', False, 'run_1 has no log')
            continue
        diffs = []
        for n, other in enumerate(records[1:], 2):
            if other is None:
                diffs.append(f'run_{n} has no log')
                continue
            a, b = first[part], other[part]
            at = next((i for i in range(max(len(a), len(b))) if i >= len(a) or i >= len(b) or a[i] != b[i]), None)
            if at is not None:   # the first difference, each side cut to 150 characters (all: comparison.txt)
                diffs.append(f'run_{n} differs from run_1 at {at + 1}: '
                             f'{record_text(part, a[at])[:150] if at < len(a) else "(none)"} | '
                             f'{record_text(part, b[at])[:150] if at < len(b) else "(none)"}')
        for i, item in enumerate(first[part]):
            same = all(r is not None and i < len(r[part]) and r[part][i] == item for r in records[1:])
            lines.append(f'  {i + 1:3d} {"  " if same else "!="} {record_text(part, item)}')
            for n, other in enumerate(records[1:], 2):
                if not same and other is not None and i < len(other[part]) and other[part][i] != item:
                    lines.append(f'      run_{n}: {record_text(part, other[part][i])}')
        for n, other in enumerate(records[1:], 2):
            for i in range(len(first[part]), len(other[part]) if other else 0):
                lines.append(f'  {i + 1:3d} != run_{n} only: {record_text(part, other[part][i])}')
        listed = ('' if part == 'steps' else ': ' + '; '.join(
            (f'{e["rule"]}' if part == 'events' else f'{e["question_id"]} -> {e["answer"] or "(no answer)"}')
            for e in first[part]))
        add(f'{part} the same', not diffs, '; '.join(diffs) if diffs
            else f'{len(first[part])} in each run, in the same order{listed}')
    lines.append('\nchecks:')
    lines += [f'  {"ok  " if c["ok"] else "FAIL"} {c["check"]}: {c["detail"]}' for c in checks]
    comparison = os.path.join(folder, 'comparison.txt')
    with open(comparison, 'w') as f:
        f.write('\n'.join(lines) + '\n')

    one = results[0] if results else {}
    result = {'test': test, 'repeat': base, 'variant': TESTS[base]['variant'], 'answers': TESTS[base]['answers'],
              'pass': all(c['ok'] for c in checks), 'checks': checks, 'events': one.get('events', []),
              'island': one.get('island', []), 'run_time_s': None, 'runs': results, 'comparison': comparison,
              'jsonl': None, 'launch_log': None, 'watched': None}
    with open(os.path.join(folder, 'result.json'), 'w') as f:
        json.dump(result, f, indent=1)
    print(f'{test}: {"PASS" if result["pass"] else "FAIL"}')
    for c in checks:
        print(f'  {"ok  " if c["ok"] else "FAIL"} {c["check"]}: {c["detail"]}')
    print(f'  comparison: {comparison}')
    return 0 if result['pass'] else 1


# ---------------------------------------------------------------------- report
def items_text(objects, kinds):
    counts = {}
    for o in objects:
        counts[kinds.get(o, o)] = counts.get(kinds.get(o, o), 0) + 1
    order = list(SHORT)
    plural = {'glass': 'glasses'}
    parts = [f'{n} {plural.get(k, SHORT.get(k, k) + "s")}' if n > 1 else SHORT.get(k, k)
             for k, n in sorted(counts.items(), key=lambda kv: order.index(kv[0]) if kv[0] in order else 99)]
    return ', '.join(parts) or '(empty)'


def table(header, rows):
    """A Markdown table."""
    widths = [max(len(str(r[c])) for r in [header] + rows) for c in range(len(header))]

    def line(row):
        return '| ' + ' | '.join(str(v).ljust(w) for v, w in zip(row, widths)) + ' |'
    return '\n'.join([line(header), '|' + '|'.join('-' * (w + 2) for w in widths) + '|'] + [line(r) for r in rows])


def xyz(p):
    return '(' + ', '.join(f'{v:.3f}' for v in p) + ')' if p else '?'


def report(folder):
    kinds = load_scene()['object_models']
    results = []
    for path in glob.glob(os.path.join(folder, '*', 'result.json')):
        with open(path) as f:
            results.append(json.load(f))
    results.sort(key=lambda r: int(re.sub(r'\D', '', r['test']) or 0))
    if not results:
        print(f'no results in {folder}')
        return 1
    rows, failed, runs = [], [], []   # runs: (label, result) of every single run, for the second table
    for r in results:
        repeated = r.get('runs')
        times = [x['run_time_s'] for x in repeated] if repeated is not None else [r['run_time_s']]
        rows.append([r['test'], f'{r["variant"]} ' + ', '.join(f'{q}={a}' for q, a in r['answers'].items())
                     + (f' ({r["repeat"]} {len(repeated)} times)' if repeated is not None else ''),
                     'pass' if r['pass'] else 'FAIL', ', '.join(r['events']) or 'none', items_text(r['island'], kinds),
                     ' / '.join(f'{t:.0f} s' if t is not None else '-' for t in times) or '-'])
        failed += [f'  {r["test"]}: {c["check"]}: {c["detail"]}' for c in r['checks'] if not c['ok']]
        runs += ([(f'{r["test"]} run {n}', x) for n, x in enumerate(repeated, 1)] if repeated is not None
                 else [(r['test'], r)])
    print(table(['Test', 'Variant, answers', 'Result', 'Events seen', 'Items on the island', 'Run time'], rows))
    passed = sum(r['pass'] for r in results)
    print(f'\n{passed} of {len(results)} passed.' + ('\nFailed checks:\n' + '\n'.join(failed) if failed else ''))

    rows = []
    for label, r in runs:
        w = r['watched']
        stop = (f'{w["island_stop_max_m"] * 100:.1f} cm ({w["island_stops"]} stops)'
                if w['island_stop_max_m'] is not None else '-')
        aside = (f'{w["set_aside"]["distance_m"]:.2f} m / {w["set_aside"]["error_m"] * 100:.1f} cm'
                 if w.get('set_aside') else '-')
        battery = f'{w["battery_min"]:.1f} %' if w['battery_min'] is not None else '-'
        retries = f'{len(w["retries"])}' + (': ' + '; '.join(w['retries']) if w['retries'] else '')
        nav2 = w['nav2']
        reset = ('?' if nav2 is None else 'no' if not nav2['reset'] else
                 f'yes ({nav2["heartbeats_lost"]} heartbeats lost, {nav2["reactivated"]} re-activations)')
        b = w['backwards']
        steps = b['launch_log']
        back = (f'jsonl {b["jsonl_t"]}, events {b["event_time"]}, launch log '
                + ('?' if steps is None else f'{len(steps)}' + (f' (max {max(steps):.1f} s)' if steps else '')))
        drop = '-'
        if w.get('dropped'):
            d = w['dropped']
            moved = (f', {math.dist(d["after_drop"], d["at_end"]) * 100:.1f} cm apart'
                     if d['after_drop'] and d['at_end'] else '')
            drop = f'{d["object"]} {xyz(d["after_drop"])} -> {xyz(d["at_end"])}{moved}'
        plans = ', '.join(f'{purpose} {t:.2f}' if isinstance(t, (int, float)) else f'{purpose} ?'
                          for purpose, t in w.get('plans') or []) or '-'
        run = f'{w["run_time_s"]:.0f} s' if isinstance(w.get('run_time_s'), (int, float)) else '-'
        rows.append([label, stop, aside, battery, retries, reset, back, drop, plans, run])
    print('\nWatched values (island stop target: under 8 cm; plans: make_plan by purpose, solving time in s):')
    print(table(['Test', 'Largest island stop', 'set_aside dist. / error', 'Lowest battery', 'Retries',
                 'Nav2 reset', 'Timestamps back', 'Dropped item: after drop -> at end', 'Plans solved in',
                 'Run time'], rows))
    print('\nLogs:')
    for label, r in runs:
        print(f'  {label}: {r["jsonl"] or "(no .jsonl)"}\n        {r["launch_log"]}')
    for r in results:
        if r.get('comparison'):
            print(f'  {r["test"]} comparison: {r["comparison"]}')
    return 0 if passed == len(results) else 1


def main():
    usage = __doc__.split('\n\n')[1]
    args = sys.argv[1:]
    if args[:1] == ['list']:
        print(' '.join(TESTS))
        return 0
    if len(args) == 2 and args[0] == 'repeat':
        spec = TESTS.get(args[1], {})
        if 'repeat' in spec:
            print(spec['repeat'], spec['times'])
        return 0
    if len(args) == 3 and args[0] == 'check' and 'repeat' in TESTS.get(args[1], {}):
        return check_repeat(args[1], args[2])
    if len(args) == 3 and args[0] in ('plan', 'check') and 'variant' in TESTS.get(args[1], {}):
        return (plan if args[0] == 'plan' else check)(args[1], args[2]) or 0
    if len(args) == 2 and args[0] == 'poses':
        return poses(args[1])
    if len(args) == 2 and args[0] == 'report':
        return report(args[1])
    print(f'usage:\n{usage}\ntests: {" ".join(TESTS)}', file=sys.stderr)
    return 2


if __name__ == '__main__':
    sys.exit(main())
