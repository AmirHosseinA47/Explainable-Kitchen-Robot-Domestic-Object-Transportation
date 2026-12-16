#!/usr/bin/env python3
"""Task planner for setting the breakfast table: which item goes where (rule-based) and in which order
the robot fetches them (PDDL, solved by Fast Downward through the Unified Planning library).

Pure Python (no ROS): the skills server (kitchen_skills.py, skill make_plan) and the tests
(test/test_planner.py) use it the same way.

The request (rule-based, `request`):
  - seats: the people sit at seat_a, seat_b, ... (scene.yaml table_layout) in that order, those who want
    cereal (the first meal, breakfast_1) first, the others have bread and cheese (breakfast_2);
  - problems: a meal of which a main item is missing (meal_missing) or of which there are not enough
    per-person items for everyone who wants it (not_enough): the meal, the missing items, the people
    affected and whether the other meal can be made for them, as far as the robot knows (other_possible;
    an object not checked yet counts as there) and what of it has not been checked yet (other_unchecked,
    other_places: where those objects are kept). A switch the people accepted (`switches`: the meals
    whose problem they accepted the other meal for) gives them the other meal; a meal in `declined`
    (they declined the other meal) leaves them without breakfast, as does a problem without alternative;
  - left_out: missing optional items and the items that depend on them (no glasses without the orange
    juice); glasses only for the people having bread and cheese;
  - items: each item's island spot (scene.yaml table_layout): a person's bowl or plate on the seat's
    main spot, a glass on its side spot, the shared items on the middle spots in the order the meals
    list them. A kind's objects are taken in the order of object_models, the first ones that are there.

The plans (domain config/breakfast.pddl; a problem is written for every call):
  - plan_inspection: every needed storage place inspected, from where the robot is;
  - plan_serving: every item on its spot, from the current state (where the robot is, what it holds,
    what is already on the island, which places it has inspected), so it also serves to replan in the
    middle of a run (replan: the items of the plan in force minus those the people go on without and the
    items that depend on them, as R1: no glasses without the orange juice). Condition "perishables last": a
    perishable item (scene.yaml facts: expiry) is only taken out once every other item is on its spot.
    without=['perishables_last'] plans without it; make_plan's compare_without plans the serving both ways,
    to tell what the condition costs ("why this order?").
Actions: drive, inspect, take-out, set-down (set the carried item down on its spot); the result gives each
take-out, set-down and every drive with an item in the hand its object's `label` (scene.yaml display_names).
Both are solved by Fast Downward with A* and the blind heuristic, which finds the cheapest plan (the
shortest drive; LM-cut cannot be used, as the "perishables last" condition becomes axioms), and by
Pyperplan if Fast Downward fails (any plan; its cost is counted the same way). Fast Downward is started
without its driver script, which costs 1-2 s per call on the Windows drive (fast_downward_engine). Each result holds the
actions, the cost (cm driven, straight lines between the standing poses), the engine, the solving time,
the conditions applied and battery_needed: driving and handling at the scene.yaml battery rates, plus
20 %.

    python3 kitchen_planner.py 4 --cereal 2                       # request and plans, scene variant V0
    python3 kitchen_planner.py 3 --cereal 3 --variant V9 --switch breakfast_1
    python3 kitchen_planner.py 2 --cereal 1 --variant V2 --decline breakfast_1
    python3 kitchen_planner.py 2 --without perishables_last --at fridge
"""
import argparse
import math
import os
import shutil
import sys
import threading
import time
import warnings
import zipfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve()
# The planning packages (unified-planning, Fast Downward, Pyperplan) are installed into the project's
# .pydeps folder (pip install --target .pydeps). It is appended, so the system's packages (numpy, yaml)
# still come first.
PYDEPS = next((f / '.pydeps' for f in HERE.parents if (f / '.pydeps').is_dir()), None)
if PYDEPS is not None and str(PYDEPS) not in sys.path:
    sys.path.append(str(PYDEPS))

UNUSABLE = ('missing', 'expired')   # kitchen_knowledge.py statuses of an object that cannot be served
CONDITIONS = ('perishables_last',)  # what `without` can leave out
SEARCH = 'astar(blind())'           # Fast Downward search: the cheapest plan
MARGIN = 1.2                        # battery_needed: what the plan uses plus 20 %
AT_POSE = 0.3                       # m; this close to a standing pose the robot counts as standing there
HANDLINGS = ('take-out', 'set-down')   # actions that drain the battery per object (scene.yaml battery)


class PlanningError(Exception):
    """No plan: the planners found none or could not run."""


def config_dir():
    """The package's config folder: next to scripts/ in the sources, share/kitchen_gazebo/config when installed."""
    for folder in (HERE.parent.parent / 'config', HERE.parents[2] / 'share' / 'kitchen_gazebo' / 'config'):
        if (folder / 'scene.yaml').is_file():
            return folder
    raise FileNotFoundError(f'no config folder with scene.yaml found next to {HERE}')


def load_scene(variant='V0'):
    """scene.yaml with a variant applied (scene_variants.py)."""
    from scene_variants import apply_variant
    with open(config_dir() / 'scene.yaml') as f:
        return apply_variant(yaml.safe_load(f), variant)


def domain_file():
    return config_dir() / 'breakfast.pddl'


def pddl_name(spot):
    """Island spot name as a PDDL object: seat_a.main -> seat_a-main, middle[0] -> middle-0."""
    return spot.replace('.', '-').replace('[', '-').replace(']', '')


def joined(parts):
    """'a', 'a and b', 'a, b and c'."""
    parts = list(parts)
    return parts[0] if len(parts) == 1 else ', '.join(parts[:-1]) + ' and ' + parts[-1]


# ---------------------------------------------------------------------------------------- the request
def request(scene, people, cereal=0, inventory=None, switches=(), declined=()):
    """Who sits where, what cannot be made, what is left out and where each item goes.

    people: how many (1 to the number of seats); cereal: how many of them want cereal (the first meal of
    scene.yaml meals), the others have the second meal. inventory: {object: status} as kitchen_knowledge.py
    keeps it (unknown, present, missing, expired); missing and expired objects cannot be served, unknown
    ones count as there. switches: meals whose problem the people accepted the other meal for; declined:
    meals whose problem the people declined the other meal for (those people get nothing)."""
    meals = list(scene['meals'])
    if len(meals) != 2:
        raise ValueError(f'the request expects two meals in scene.yaml (found {len(meals)})')
    seats = [s for s in scene['table_layout'] if s.startswith('seat')]
    people, cereal = int(people), int(cereal)
    if not 1 <= people <= len(seats):
        raise ValueError(f'{people} people: the table has seats for 1 to {len(seats)}')
    if not 0 <= cereal <= people:
        raise ValueError(f'{cereal} of {people} people cannot want cereal')
    for meal in list(switches) + list(declined):
        if meal not in meals:
            raise ValueError(f'unknown meal "{meal}" in switches or declined (known: {", ".join(meals)})')
    if set(switches) & set(declined):
        raise ValueError(f'{", ".join(set(switches) & set(declined))}: switched and declined at once')
    inventory = inventory or {}
    kinds = scene['object_models']

    def usable(kind):
        return [o for o, k in kinds.items() if k == kind and inventory.get(o, 'unknown') not in UNUSABLE]

    def unusable(kind):
        return {o: inventory[o] for o, k in kinds.items() if k == kind and inventory.get(o) in UNUSABLE}

    def need(item, diners):
        return len(diners) if item.get('per_person') else int(item.get('count', 1))

    def unchecked(meal, diners):
        """The objects the meal would use for `diners` that have not been checked yet (status unknown)."""
        return [o for group in ('main', 'optional') for item in scene['meals'][meal].get(group, [])
                for o in usable(item['object'])[:need(item, diners)] if inventory.get(o, 'unknown') == 'unknown']

    def shortfall(meal, diners):
        """What of the meal's main items is short for `diners`: the kinds with none there (missing) and the
        kinds with too few ({kind: {'have', 'need'}})."""
        missing, short = [], {}
        for item in scene['meals'][meal]['main']:
            have, wanted = len(usable(item['object'])), need(item, diners)
            if have == 0:
                missing.append(item['object'])
            elif have < wanted:
                short[item['object']] = {'have': have, 'need': wanted}
        return missing, short

    wants = {seat: meals[0] if i < cereal else meals[1] for i, seat in enumerate(seats[:people])}
    eaters = {m: [s for s in wants if wants[s] == m] for m in meals}
    served = {m: list(eaters[m]) for m in meals}
    problems = []
    for meal in meals:
        if not eaters[meal]:
            continue
        missing, short = shortfall(meal, eaters[meal])
        why = {o: s for kind in missing + list(short) for o, s in unusable(kind).items()}
        for kind in missing:
            if kind not in kinds.values():   # no object of that kind in the scene at all
                why[kind] = 'missing'
        if missing:
            problems.append({'kind': 'meal_missing', 'meal': meal, 'name': scene['meals'][meal].get('name', meal),
                             'missing': list(why), 'why': why, 'people': list(eaters[meal])})
            served[meal] = []
        elif short:
            have = min(s['have'] for s in short.values())
            problems.append({'kind': 'not_enough', 'meal': meal, 'name': scene['meals'][meal].get('name', meal),
                             'missing': list(why), 'why': why, 'short': short, 'people': eaters[meal][have:]})
            served[meal] = eaters[meal][:have]
    for p in problems:   # can the other meal be made for the people affected (besides its own people)?
        other = meals[1] if p['meal'] == meals[0] else meals[0]
        missing, short = shortfall(other, served[other] + p['people'])
        possible = not missing and not short
        todo = unchecked(other, served[other] + p['people']) if possible else []
        other_why = {o: s for kind in missing + list(short) for o, s in unusable(kind).items()}
        other_why.update({kind: 'missing' for kind in missing if kind not in kinds.values()})
        p.update(short_name=scene['meals'][p['meal']].get('short_name', p['name']), other_meal=other,
                 other_name=scene['meals'][other].get('name', other), other_possible=possible,
                 other_missing=list(other_why), other_why=other_why, other_unchecked=todo,
                 other_places=list(dict.fromkeys(scene['storage'][o]['place'] for o in todo)),
                 switched=p['meal'] in switches, declined=p['meal'] in declined)
        if p['switched']:
            if not p['other_possible']:
                raise ValueError(f'the people affected by the {p["kind"]} problem of {p["meal"]} cannot switch: '
                                 f'{other} cannot be made for them either')
            served[other] = sorted(served[other] + p['people'], key=seats.index)
    meal_of = {s: m for m in meals for s in served[m]}
    seat_list = [{'seat': s, 'wants': wants[s], 'meal': meal_of.get(s),
                  'switched': meal_of.get(s) not in (None, wants[s])} for s in wants]

    items, left_out, middle = {}, [], [f'middle[{i}]' for i in range(len(scene['table_layout'].get('middle', [])))]
    for meal in meals:
        diners = served[meal]
        if not diners:
            continue
        spec = scene['meals'][meal]
        left = set()
        for item in spec.get('optional', []):   # a missing optional item, then those that depend on it
            if len(usable(item['object'])) < need(item, diners):
                left.add(item['object'])
                left_out.append({'kind': item['object'], 'meal': meal, 'reason': 'missing',
                                 'why': unusable(item['object']) or {item['object']: 'missing'},
                                 'people': diners if item.get('per_person') else []})
        for item in spec.get('optional', []):
            if item['object'] not in left and item.get('requires') in left:
                left.add(item['object'])
                left_out.append({'kind': item['object'], 'meal': meal, 'reason': 'requires',
                                 'requires': item['requires'], 'objects': usable(item['object'])[:need(item, diners)],
                                 'people': diners if item.get('per_person') else []})
        for group in ('main', 'optional'):
            for item in spec.get(group, []):
                if item['object'] in left:
                    continue
                have = usable(item['object'])
                if item.get('per_person'):
                    for seat, obj in zip(diners, have):
                        items[obj] = f'{seat}.{"main" if group == "main" else "side"}'
                else:
                    if not middle:
                        raise ValueError('more shared items than middle spots on the island')
                    for obj in have[:need(item, diners)]:
                        items[obj] = middle.pop(0)
    places = list(dict.fromkeys(scene['storage'][o]['place'] for o in items))
    return {'people': people, 'cereal': cereal, 'seats': seat_list, 'problems': problems, 'left_out': left_out,
            'items': items, 'places': places, 'switches': [p['meal'] for p in problems if p['switched']],
            'declined': [p['meal'] for p in problems if p['declined']]}


# ---------------------------------------------------------------------------------------- PDDL
def robot_place(scene, robot_at):
    """('<standing pose>', None) for a position at a standing pose (the nearest one: the bread box and cabinet poses
    are 28 cm apart), or ('here', (x, y)) for a position that is not at one."""
    if isinstance(robot_at, str):
        if robot_at not in scene['standing_poses']:
            raise ValueError(f'unknown place "{robot_at}" (known: {", ".join(scene["standing_poses"])})')
        return robot_at, None
    x, y = float(robot_at[0]), float(robot_at[1])
    off, name = min((math.dist((x, y), pose[:2]), name) for name, pose in scene['standing_poses'].items())
    return (name, None) if off < AT_POSE else ('here', (x, y))


def distances(scene, places, here=None):
    """Centimetres between the standing poses of `places` (and 'here' at `here`), every ordered pair."""
    xy = {p: tuple(scene['standing_poses'][p][:2]) if p != 'here' else here for p in places}
    return {(a, b): round(100 * math.dist(xy[a], xy[b])) for a in places for b in places if a != b}


def problem_text(title, name, places, dist, init, goal, spots=(), items=()):
    """A PDDL problem of the breakfast domain, with comments. `places` without the domain's constant island."""
    lines = [f'; {line}' for line in title] + [f'(define (problem {name})', '  (:domain breakfast)', '  (:objects']
    others = [p for p in places if p != 'island']
    lines.append(f'    {" ".join(others)} - place   ; and island, a constant of the domain' if others
                 else '    ; places: only island, a constant of the domain')
    if spots:
        lines.append(f'    {" ".join(spots)} - spot')
    if items:
        lines.append(f'    {" ".join(items)} - item')
    lines += ['  )', '  (:init']
    lines += [f'    {fact}' for fact in init]
    lines.append('    ; distances between the standing poses (cm)')
    lines += [f'    (= (distance {a} {b}) {d})' for (a, b), d in dist.items()]
    lines += ['    (= (total-cost) 0))', '  (:goal (and']
    lines += [f'    {atom}' for atom in goal]
    lines += ['  ))', '  (:metric minimize (total-cost)))', '']
    return '\n'.join(lines)


def plan_inspection(scene, places, robot_at='counter', inspected=(), domain=None, timeout=30.0):
    """A plan that inspects every place of `places` (storage places) not inspected yet, from `robot_at`
    (a standing pose name or x, y)."""
    todo = [p for p in dict.fromkeys(places) if p not in inspected]
    start, here = robot_place(scene, robot_at)
    for p in todo:
        if p not in scene['standing_poses']:
            raise ValueError(f'unknown place "{p}"')
    all_places = list(dict.fromkeys([start] + todo + ['island']))
    dist = distances(scene, all_places, here)
    title = [f'Inspection tour: {", ".join(todo) or "nothing to inspect"}, from {start}'
             + (f' ({here[0]:.2f}, {here[1]:.2f})' if here else '') + ' (kitchen_planner.py)']
    init = [f'(robot-at {start})', '(hand-empty)'] + [f'(inspected {p})' for p in inspected if p in all_places]
    text = problem_text(title, 'inspection', all_places, dist, init, [f'(inspected {p})' for p in todo])
    return finish('inspection', scene, text, dist, {}, [], solve(text, domain, timeout) if todo else None)


def plan_serving(scene, items, robot_at='counter', inspected=(), held=None, on_island=None, without=(), domain=None,
                 timeout=30.0):
    """A plan that puts every item of `items` ({object: island spot}) on its spot, from the current state:
    the robot at `robot_at` (standing pose name or x, y), holding `held` (an object or None), the items of
    `on_island` already on the island (an object there counts as on its spot), the places `inspected` looked
    into. The others are where scene.yaml storage keeps them. without=['perishables_last'] leaves out that
    condition."""
    for c in without:
        if c not in CONDITIONS:
            raise ValueError(f'unknown condition "{c}" (known: {", ".join(CONDITIONS)})')
    on_island = on_island or {}
    if held and held not in items:
        raise ValueError(f'the robot holds the {held}, which is not to be served: it must put it down first')
    start, here = robot_place(scene, robot_at)
    stored = [o for o in items if o != held and o not in on_island]
    all_places = list(dict.fromkeys([start] + [scene['storage'][o]['place'] for o in stored] + ['island']))
    dist = distances(scene, all_places, here)
    perishable = set(scene['facts'].get('expiry', {}))
    conditions = [c for c in CONDITIONS if c not in without]
    spots = {pddl_name(s): s for s in items.values()}
    init = [f'(robot-at {start})', f'(holding {held})' if held else '(hand-empty)']
    if 'perishables_last' in conditions:
        init.append('(perishables-last)')
    init += [f'(inspected {p})' for p in inspected if p in all_places]
    init.append('; the items: where each is (kept, in the hand, on the island) and its spot on the island')
    for o, spot in items.items():
        where = ('' if o == held else f'(on {o} {pddl_name(spot)}) (placed {o}) ' if o in on_island
                 else f'(stored {o} {scene["storage"][o]["place"]}) ')
        init.append(f'{where}(wanted-at {o} {pddl_name(spot)})' + (f' (perishable {o})' if o in perishable else ''))
    title = [f'Serving {len(items)} item{"" if len(items) == 1 else "s"} from {start}'
             + (f' ({here[0]:.2f}, {here[1]:.2f})' if here else '') + ' (kitchen_planner.py)',
             f'conditions: {", ".join(conditions) or "none"}'
             + (f'; without: {", ".join(without)}' if without else '')]
    text = problem_text(title, 'serving', all_places, dist, init, [f'(on {o} {pddl_name(s)})' for o, s in items.items()],
                        list(spots), list(items))
    todo = [o for o in items if o not in on_island]
    return finish('serving', scene, text, dist, spots, conditions, solve(text, domain, timeout) if todo else None,
                  held)


# ---------------------------------------------------------------------------------------- solving
_UP = {}
_UP_LOCK = threading.Lock()


def up_modules():
    """Imports Unified Planning once, quiet (no engine credits). Its check that no two things of a problem
    share a name stays on (the domain's action set-down is not named place, like the type)."""
    with _UP_LOCK:
        if not _UP:
            from unified_planning import engines
            from unified_planning.io import PDDLReader
            from unified_planning.model import Problem
            from unified_planning.shortcuts import CompilationKind, Compiler, OneshotPlanner, get_environment
            env = get_environment()
            env.credits_stream = None
            _UP.update(env=env, engines=engines, PDDLReader=PDDLReader, Problem=Problem, OneshotPlanner=OneshotPlanner,
                       Compiler=Compiler, CompilationKind=CompilationKind, fast_downward=fast_downward_engine())
    return _UP


def fast_downward_engine():
    """The Fast Downward engine of Unified Planning, started without its driver script.

    On the Windows drive (/mnt/e in WSL) every file Python opens takes ~5 ms, and the driver loads the
    translator's ~40 modules anew for every call: 1-2 s before the planner works at all (the translation
    and the search take ~0.1 s here). This engine runs the same translator from one zip of its modules
    (made once, in .pydeps) and then the search binary, as the driver would; Unified Planning writes the
    PDDL files and reads the plan back as usual. Without .pydeps: the engine as it comes (None)."""
    if PYDEPS is None:
        return None
    from up_fast_downward.fast_downward import FastDownwardPDDLPlanner
    bin_dir = Path(sys.modules['up_fast_downward'].__file__).parent / 'downward' / 'builds' / 'release' / 'bin'
    source, archive = bin_dir / 'translate', PYDEPS / 'fast_downward_translate.zip'
    newest = max(p.stat().st_mtime for p in source.rglob('*.py'))
    if not archive.is_file() or archive.stat().st_mtime < newest:
        part = archive.with_name(f'{archive.name}.{os.getpid()}')
        with zipfile.PyZipFile(part, 'w') as z:
            z.writepy(str(source))
        os.replace(part, archive)
    # $0 python, $1 the zip, $2 domain, $3 problem, $4 SAS file, $5 search binary, $6 plan file, $7 search
    script = ('cd "$(dirname "$6")" && PYTHONPATH="$1" "$0" -m translate "$2" "$3" --sas-file "$4" > /dev/null '
              '&& "$5" --search "$7" --internal-plan-file "$6" < "$4"')

    class FastDownwardDirect(FastDownwardPDDLPlanner):
        def _get_cmd(self, domain_filename, problem_filename, plan_filename):
            sas = os.path.join(os.path.dirname(plan_filename), 'output.sas')
            return ['/bin/sh', '-c', script, sys.executable, str(archive), domain_filename, problem_filename, sas,
                    str(bin_dir / 'downward'), plan_filename, self._fd_search_config]

    return FastDownwardDirect


def solve(text, domain=None, timeout=30.0):
    """Solves a problem of the breakfast domain: Fast Downward, Pyperplan if that fails. Returns
    {'actions': [(name, [args])], 'engine', 'search', 'optimal', 'solve_time_s', 'fallback_reason'}."""
    up = up_modules()
    status = up['engines'].PlanGenerationResultStatus
    solved = (status.SOLVED_SATISFICING, status.SOLVED_OPTIMALLY)
    with open(domain or domain_file()) as f:
        domain_text = f.read()
    with warnings.catch_warnings():   # "cannot establish whether ... can solve" (see below)
        warnings.simplefilter('ignore')
        problem = up['PDDLReader'](environment=up['env']).parse_problem_string(domain_text, text)
        try:
            t0 = time.monotonic()
            engine = (up['fast_downward'](fast_downward_search_config=SEARCH) if up['fast_downward'] else
                      up['OneshotPlanner'](name='fast-downward', params={'fast_downward_search_config': SEARCH}))
            # The distance of a place to itself is left undefined (drive needs two places): Unified Planning
            # then cannot tell whether the engine supports the problem; warn (as OneshotPlanner does), not fail.
            engine.error_on_failed_checks = False
            with engine as planner:
                result = planner.solve(problem, timeout=timeout)
            took = time.monotonic() - t0
            if result.status in solved:
                return {'actions': actions_of(result.plan), 'engine': 'fast-downward', 'search': SEARCH,
                        'optimal': True, 'solve_time_s': round(took, 3), 'fallback_reason': None}
            if result.status == status.UNSOLVABLE_PROVEN:
                raise PlanningError(f'Fast Downward found no plan ({result.status.name})')
            reason = f'Fast Downward: {result.status.name}'
        except PlanningError:
            raise
        except Exception as e:  # noqa: BLE001 - any failure of the main planner: try the fallback
            reason = f'Fast Downward failed: {e!r}'
        return solve_pyperplan(up, problem, reason, solved, timeout)


def solve_pyperplan(up, problem, reason, solved, timeout):
    """Pyperplan takes STRIPS only: a copy without the distances (and so without costs), the quantifier
    expanded, grounded with the static facts (perishable, wanted-at, ...), disjunctions and negations
    compiled away. The plan is mapped back to the domain's actions."""
    t0 = time.monotonic()
    strips = up['Problem'](problem.name, problem.environment)
    for fluent in problem.fluents:
        if fluent.type.is_bool_type():
            strips.add_fluent(fluent, default_initial_value=False)
    strips.add_objects(problem.all_objects)
    for action in problem.actions:
        strips.add_action(action)
    for fact, value in problem.explicit_initial_values.items():
        if fact.fluent().type.is_bool_type():
            strips.set_initial_value(fact, value)
    for goal in problem.goals:
        strips.add_goal(goal)
    kind = up['CompilationKind']
    with up['Compiler'](names=['up_quantifiers_remover', 'up_grounder', 'up_disjunctive_conditions_remover',
                               'up_negative_conditions_remover'],
                        compilation_kinds=[kind.QUANTIFIERS_REMOVING, kind.GROUNDING,
                                           kind.DISJUNCTIVE_CONDITIONS_REMOVING,
                                           kind.NEGATIVE_CONDITIONS_REMOVING]) as compiler:
        compiled = compiler.compile(strips)
    with up['OneshotPlanner'](name='pyperplan') as planner:
        result = planner.solve(compiled.problem, timeout=timeout)
    took = time.monotonic() - t0
    if result.status not in solved:
        raise PlanningError(f'{reason}; Pyperplan found no plan either ({result.status.name})')
    plan = result.plan.replace_action_instances(compiled.map_back_action_instance)
    return {'actions': actions_of(plan), 'engine': 'pyperplan', 'search': 'wastar(hadd)', 'optimal': False,
            'solve_time_s': round(took, 3), 'fallback_reason': reason}


def actions_of(plan):
    return [(a.action.name, [str(p) for p in a.actual_parameters]) for a in plan.actions]


def finish(kind, scene, text, dist, spots, conditions, solved, held=None):
    """The result of a plan: the actions in words of the scene (spot names as in table_layout), cost and battery.
    A drive with an item in the hand (from a take-out, or `held` at the start) names it (`carrying`); every
    action with an item has its `label` (scene.yaml display_names)."""
    names = scene.get('display_names', {})
    actions, carrying = [], held
    for name, args in (solved or {}).get('actions', []):
        if name == 'drive':
            a = {'action': 'drive', 'from': args[0], 'to': args[1], 'distance_m': dist[(args[0], args[1])] / 100}
            if carrying:
                a['carrying'] = carrying
        elif name == 'inspect':
            a = {'action': 'inspect', 'place': args[0]}
        elif name == 'take-out':
            a = {'action': 'take-out', 'object': args[0], 'place': args[1]}
            carrying = args[0]
        else:
            a = {'action': 'set-down', 'object': args[0], 'spot': spots.get(args[1], args[1])}
            carrying = None
        item = a.get('object') or a.get('carrying')
        if item:
            a['label'] = names.get(item, f'the {item}')
        a['pddl'] = f'({name} {" ".join(args)})'
        actions.append(a)
    cost = sum(dist[(a['from'], a['to'])] for a in actions if a['action'] == 'drive')
    result = {'plan': kind, 'actions': actions, 'cost': cost, 'cost_unit': 'cm driven', 'driving_m': cost / 100,
              'handlings': sum(a['action'] in HANDLINGS for a in actions), 'conditions': conditions,
              'engine': solved['engine'] if solved else None, 'search': solved['search'] if solved else None,
              'optimal': solved['optimal'] if solved else True,
              'solve_time_s': solved['solve_time_s'] if solved else 0.0,
              'fallback_reason': solved['fallback_reason'] if solved else None, 'problem': text}
    result['battery_needed'] = battery_needed(scene, result)
    result['plan_text'] = plan_text(result)
    return result


def battery_needed(scene, plan):
    """Battery (percent) a plan needs: metres driven (straight lines between the standing poses) and objects
    handled (take-out, set-down) at the scene.yaml battery rates, plus 20 %. `plan`: a result or a list of actions."""
    actions = plan['actions'] if isinstance(plan, dict) else plan
    rates = scene['battery']
    driven = sum(a.get('distance_m', 0.0) for a in actions)
    handled = sum(a['action'] in HANDLINGS for a in actions)
    return round(MARGIN * (driven * float(rates['per_metre']) + handled * float(rates['per_handling'])), 1)


def plan_text(result):
    """The plan as a file: one action per line (as Fast Downward writes it), then cost, engine and time."""
    lines = [a['pddl'] for a in result['actions']]
    if result['engine']:
        lines.append(f'; cost = {result["cost"]} ({result["cost_unit"]}: {result["driving_m"]:.2f} m), '
                     f'{len(result["actions"])} actions, engine {result["engine"]} ({result["search"]}), '
                     f'solved in {result["solve_time_s"]:.2f} s'
                     + (f' after {result["fallback_reason"]}' if result['fallback_reason'] else ''))
    else:
        lines.append('; nothing to plan: the goal holds already')
    lines.append(f'; conditions: {", ".join(result["conditions"]) or "none"}; battery needed: {result["battery_needed"]} %')
    return '\n'.join(lines) + '\n'


# ---------------------------------------------------------------------------------------- everything at once
def make_plan(scene, people, cereal=0, inventory=None, switches=(), robot_at='counter', inspected=(), held=None,
              on_island=None, without=(), domain=None, declined=(), compare_without=()):
    """The request, then the inspection tour of the needed storage places not inspected yet, then serving from
    where the tour ends. Returns the request's seats, problems, left_out and items, both plans and the whole:
    the ordered actions, cost, solving time, conditions and battery_needed. compare_without (e.g.
    ['perishables_last']): the serving is also planned without those conditions, from the same state, to tell
    what they cost (`compared`: without, cost and driving_m of the whole plan that way, and its serving plan)."""
    req = request(scene, people, cereal, inventory, switches, declined)
    on_island = on_island or {}
    needed = list(dict.fromkeys(scene['storage'][o]['place'] for o in req['items'] if o != held and o not in on_island))
    inspection = plan_inspection(scene, needed, robot_at, inspected, domain)
    tour_end = next((a['place'] for a in reversed(inspection['actions']) if a['action'] == 'inspect'), None)
    state = (tour_end or robot_at, list(dict.fromkeys(list(inspected) + needed)), held, on_island)
    serving = plan_serving(scene, req['items'], *state, without, domain)
    actions = inspection['actions'] + serving['actions']
    engines = [p['engine'] for p in (inspection, serving) if p['engine']]
    result = {**{k: req[k] for k in ('seats', 'problems', 'left_out', 'items', 'switches', 'declined')},
              'places': needed, 'inspection': inspection, 'serving': serving, 'actions': actions,
              'cost': inspection['cost'] + serving['cost'], 'driving_m': (inspection['cost'] + serving['cost']) / 100,
              'handlings': serving['handlings'], 'engine': joined(dict.fromkeys(engines)) if engines else None,
              'solve_time_s': round(inspection['solve_time_s'] + serving['solve_time_s'], 3),
              'conditions': serving['conditions'], 'battery_needed': battery_needed(scene, actions)}
    if compare_without:
        other = plan_serving(scene, req['items'], *state, list(dict.fromkeys(list(without) + list(compare_without))),
                             domain)
        result['compared'] = {'without': list(compare_without), 'cost': inspection['cost'] + other['cost'],
                              'driving_m': (inspection['cost'] + other['cost']) / 100, 'serving': other}
    return result


def dependents(scene, items, lost, on_island=(), held=None):
    """The items of `items` that depend on a lost object (rule R1: no glasses without the orange juice): those
    whose kind `requires` a kind (scene.yaml meals, optional items) of which no object is left to serve once the
    `lost` objects are gone. Items already on the island (or in the hand) stay and are not counted.
    {object: kind it needs}."""
    kinds = scene['object_models']
    needs = {i['object']: i['requires'] for spec in scene['meals'].values() for i in spec.get('optional', [])
             if i.get('requires')}
    left = {kinds.get(o, o) for o in items if o not in lost}
    return {o: needs[kinds.get(o, o)] for o in items if o not in lost and o not in on_island and o != held
            and kinds.get(o, o) in needs and needs[kinds.get(o, o)] not in left}


def replan(scene, items, drop=(), robot_at='counter', inspected=(), held=None, on_island=None, without=(), domain=None):
    """The rest of a plan in the middle of a run, after the people agreed to go on without the objects `drop`
    (gone, dropped or expired): the items of the plan in force (`items`, {object: island spot}) minus those and
    the items that depend on them (`dependents`: the glasses once the orange juice is lost, unless they are on the
    island already), each keeping its spot, served from the current state (see plan_serving; a needed place not
    inspected yet is inspected on the way). The same shape as make_plan's result, without the request's seats and
    problems; `dropped` lists the lost objects, then their dependents."""
    lost = [o for o in drop if o in items]
    needing = dependents(scene, items, lost, on_island or {}, held)
    rest = {o: spot for o, spot in items.items() if o not in lost and o not in needing}
    on_island = {o: spot for o, spot in (on_island or {}).items() if o in rest}
    inspection = plan_inspection(scene, [], robot_at, inspected, domain)   # nothing: a placeholder of the shape
    serving = plan_serving(scene, rest, robot_at, inspected, held, on_island, without, domain)
    return {'items': rest, 'dropped': lost + list(needing), 'dependents': needing, 'places': [],
            'inspection': inspection, 'serving': serving, 'actions': serving['actions'], 'cost': serving['cost'],
            'driving_m': serving['driving_m'], 'handlings': serving['handlings'], 'engine': serving['engine'],
            'solve_time_s': serving['solve_time_s'], 'conditions': serving['conditions'],
            'battery_needed': serving['battery_needed']}


def write_files(result, folder, stem, domain=None):
    """Writes <stem>_domain.pddl, <stem>_problem.pddl and <stem>_plan.txt of a plan result into `folder`."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    paths = [folder / f'{stem}_domain.pddl', folder / f'{stem}_problem.pddl', folder / f'{stem}_plan.txt']
    shutil.copyfile(domain or domain_file(), paths[0])
    paths[1].write_text(result['problem'])
    paths[2].write_text(result['plan_text'])
    return [str(p) for p in paths]


def describe(result):
    """A plan result in a few lines (for the command line)."""
    if not result['engine']:
        return f'{result["plan"]}: nothing to plan'
    head = (f'{result["plan"]}: {len(result["actions"])} actions, cost {result["cost"]} cm ({result["driving_m"]:.2f} m), '
            f'{result["engine"]} {result["search"]} in {result["solve_time_s"]:.2f} s, conditions: '
            f'{", ".join(result["conditions"]) or "none"}, battery needed {result["battery_needed"]} %')
    return head + ''.join(f'\n  {i + 1:2d}. {a["pddl"]}' for i, a in enumerate(result['actions']))


def main():
    parser = argparse.ArgumentParser(description='Plan setting the breakfast table (prints the request and the plans).')
    parser.add_argument('people', type=int)
    parser.add_argument('--cereal', type=int, default=0, help='how many of them want cereal (default 0)')
    parser.add_argument('--variant', default='V0', help='scene variant; its absent objects count as missing')
    parser.add_argument('--switch', action='append', default=[], help='a meal whose problem the people accepted '
                        'the other meal for (repeatable)')
    parser.add_argument('--decline', action='append', default=[], help='a meal whose problem the people declined '
                        'the other meal for (repeatable)')
    parser.add_argument('--without', action='append', default=[], help='a condition to leave out: perishables_last')
    parser.add_argument('--at', default='counter', help='where the robot stands (standing pose, default counter)')
    args = parser.parse_args()
    scene = load_scene(args.variant)
    inventory = {o: 'present' if o in scene['objects'] else 'missing' for o in scene['object_models']}
    compare = [c for c in CONDITIONS if c not in args.without]
    result = make_plan(scene, args.people, args.cereal, inventory, args.switch, args.at, without=args.without,
                       declined=args.decline, compare_without=compare)
    for seat in result['seats']:
        print(f'{seat["seat"]}: wants {seat["wants"]}, gets {seat["meal"]}' + (' (switched)' if seat['switched'] else ''))
    for p in result['problems']:
        print(f'problem {p["kind"]}: {p["meal"]} ({", ".join(p["missing"])}) for {", ".join(p["people"])}; '
              f'{p["other_meal"]} {"possible" if p["other_possible"] else "not possible"} for them'
              + (', switched' if p['switched'] else ', declined' if p['declined'] else ''))
    for item in result['left_out']:
        print(f'left out: {item["kind"]} ({item["reason"]}' + (f' {item["requires"]})' if item.get('requires') else ')'))
    print('items: ' + ', '.join(f'{o} -> {s}' for o, s in result['items'].items()))
    print(describe(result['inspection']))
    print(describe(result['serving']))
    print(f'total: cost {result["cost"]} cm, solving {result["solve_time_s"]:.2f} s, battery needed '
          f'{result["battery_needed"]} %')
    if result.get('compared'):
        c = result['compared']
        print(f'without {", ".join(c["without"])}: cost {c["cost"]} cm ({result["cost"] - c["cost"]} cm less)')


if __name__ == '__main__':
    main()
