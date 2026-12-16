"""Tests of the task planner (scripts/kitchen_planner.py), without the simulation.

    cd src/kitchen_gazebo && python3 -m pytest test/test_planner.py -v

The scene variants of config/scene.yaml set up what is missing: an object the variant leaves out counts
as missing, every other one as present (as after the inspection tour). Every plan is checked by playing
it through (check_plan): each action's precondition holds when it comes, and at the end every item is on
its spot.
"""
import math
import sys
from functools import lru_cache
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import kitchen_planner as kp  # noqa: E402

SOLVES = []   # every plan result (inspection, serving) made by the tests: each solve must take under 2 s


def inventory(scene):
    return {o: 'present' if o in scene['objects'] else 'missing' for o in scene['object_models']}


@lru_cache(maxsize=None)
def scene_of(variant):
    return kp.load_scene(variant)


@lru_cache(maxsize=None)
def planned(variant, people, cereal, switches=(), robot_at='counter', without=(), declined=()):
    """make_plan for a request in a variant (cached: several tests look at the same plan)."""
    scene = scene_of(variant)
    result = kp.make_plan(scene, people, cereal, inventory(scene), switches, robot_at, without=without,
                          declined=declined)
    SOLVES.extend(r for r in (result['inspection'], result['serving']) if r['engine'])
    return result


def check_plan(scene, actions, items, robot_at, inspected=(), held=None, on_island=(), perishables_last=True):
    """Plays the plan through from the given state; fails on the first action whose precondition does not hold."""
    at = kp.robot_place(scene, robot_at)[0]
    seen, placed, hand = set(inspected), set(on_island), held
    stored = {o: scene['storage'][o]['place'] for o in items if o != held and o not in placed}
    perishable = set(scene['facts']['expiry'])
    for i, a in enumerate(actions):
        step = f'step {i + 1} {a["pddl"]}'
        if a['action'] == 'drive':
            assert a['from'] == at and a['to'] != at, step
            at = a['to']
        elif a['action'] == 'inspect':
            assert a['place'] == at, step
            seen.add(at)
        elif a['action'] == 'take-out':
            assert a['place'] == at == stored.get(a['object']), f'{step}: not at its storage place'
            assert at in seen, f'{step}: take-out before the place was inspected'
            assert hand is None, f'{step}: the hand holds the {hand}'
            if perishables_last and a['object'] in perishable:
                waiting = [o for o in items if o not in perishable and o not in placed]
                assert not waiting, f'{step}: perishable taken out before {waiting} are on their spots'
            del stored[a['object']]
            hand = a['object']
        elif a['action'] == 'set-down':
            assert at == 'island' and hand == a['object'], step
            assert a['spot'] == items[a['object']], f'{step}: wrong spot'
            placed.add(hand)
            hand = None
        else:
            pytest.fail(f'{step}: unknown action {a["action"]}')
    assert placed == set(items) and hand is None, f'not served: {set(items) - placed}'


def tour_length(scene, start, places):
    """Centimetres of visiting `places` in this order from `start` (the yardstick for the inspection tour)."""
    stops = [kp.robot_place(scene, start)] + [(p, None) for p in places]
    xy = [here or scene['standing_poses'][name][:2] for name, here in stops]
    return sum(round(100 * math.dist(a, b)) for a, b in zip(xy, xy[1:]) if a != b)


# ---------------------------------------------------------------------------------------- requests
def test_one_person_cereal():
    r = planned('V0', 1, 1)
    assert [(s['seat'], s['meal']) for s in r['seats']] == [('seat_a', 'breakfast_1')]
    assert r['items'] == {'milk': 'middle[0]', 'breakfast_cereal': 'middle[1]', 'bowl': 'seat_a.main'}
    assert not r['problems'] and not r['left_out']
    assert r['places'] == ['fridge', 'oven', 'counter']


def test_two_people_mixed():
    r = planned('V0', 2, 1)
    assert [(s['seat'], s['meal']) for s in r['seats']] == [('seat_a', 'breakfast_1'), ('seat_b', 'breakfast_2')]
    assert r['items'] == {'milk': 'middle[0]', 'breakfast_cereal': 'middle[1]', 'bowl': 'seat_a.main',
                          'bread': 'middle[2]', 'cheese': 'middle[3]', 'plate_1': 'seat_b.main',
                          'orange_juice': 'middle[4]', 'glass_1': 'seat_b.side'}
    assert not r['problems'] and not r['left_out']


def test_four_people_two_and_two():
    r = planned('V0', 4, 2)
    assert [s['meal'] for s in r['seats']] == ['breakfast_1', 'breakfast_1', 'breakfast_2', 'breakfast_2']
    assert len(r['items']) == 11
    assert r['items']['bowl'] == 'seat_a.main' and r['items']['bowl_2'] == 'seat_b.main'
    assert r['items']['plate_1'] == 'seat_c.main' and r['items']['plate_2'] == 'seat_d.main'
    # glasses only for the people having bread and cheese
    assert {o: s for o, s in r['items'].items() if o.startswith('glass')} == {'glass_1': 'seat_c.side',
                                                                             'glass_2': 'seat_d.side'}
    assert sum(a['action'] == 'set-down' for a in r['actions']) == 11


def test_v1_no_juice_leaves_out_the_glasses():
    r = planned('V1', 2, 0)
    assert not r['problems']
    assert [(i['kind'], i['reason']) for i in r['left_out']] == [('orange_juice', 'missing'), ('glass', 'requires')]
    assert r['left_out'][1]['requires'] == 'orange_juice' and r['left_out'][1]['objects'] == ['glass_1', 'glass_2']
    assert sorted(r['items']) == ['bread', 'cheese', 'plate_1', 'plate_2']


def test_v2_no_milk():
    r = planned('V2', 1, 1)
    [p] = r['problems']
    assert (p['kind'], p['meal'], p['missing'], p['people']) == ('meal_missing', 'breakfast_1', ['milk'], ['seat_a'])
    assert p['other_meal'] == 'breakfast_2' and p['other_possible'] and not p['switched']
    assert r['items'] == {} and r['actions'] == [] and r['seats'][0]['meal'] is None


def test_v4_no_milk_and_no_bread_has_no_alternative():
    r = planned('V4', 1, 1)
    [p] = r['problems']
    assert p['kind'] == 'meal_missing' and p['missing'] == ['milk'] and not p['other_possible']
    with pytest.raises(ValueError):
        kp.request(scene_of('V4'), 1, 1, inventory(scene_of('V4')), ['breakfast_1'])


def test_v9_three_want_cereal_two_bowls():
    r = planned('V9', 3, 3)
    [p] = r['problems']
    assert (p['kind'], p['meal'], p['people']) == ('not_enough', 'breakfast_1', ['seat_c'])
    assert p['short'] == {'bowl': {'have': 2, 'need': 3}} and p['missing'] == ['bowl_3', 'bowl_4']
    assert p['other_possible']
    assert sorted(r['items']) == ['bowl', 'bowl_2', 'breakfast_cereal', 'milk']


def test_switch_accepted():
    r = planned('V2', 2, 1, ('breakfast_1',))
    assert [(s['seat'], s['meal'], s['switched']) for s in r['seats']] == [('seat_a', 'breakfast_2', True),
                                                                            ('seat_b', 'breakfast_2', False)]
    assert r['problems'][0]['switched'] and r['switches'] == ['breakfast_1']
    assert r['items'] == {'bread': 'middle[0]', 'cheese': 'middle[1]', 'plate_1': 'seat_a.main',
                          'plate_2': 'seat_b.main', 'orange_juice': 'middle[2]', 'glass_1': 'seat_a.side',
                          'glass_2': 'seat_b.side'}
    v9 = planned('V9', 3, 3, ('breakfast_1',))
    assert v9['items']['plate_1'] == 'seat_c.main' and v9['items']['glass_1'] == 'seat_c.side'


def test_switch_declined():
    r = planned('V2', 2, 1, declined=('breakfast_1',))
    [p] = r['problems']
    assert p['declined'] and not p['switched'] and r['declined'] == ['breakfast_1'] and r['switches'] == []
    assert [(s['seat'], s['meal']) for s in r['seats']] == [('seat_a', None), ('seat_b', 'breakfast_2')]
    assert r['items'] == {'bread': 'middle[0]', 'cheese': 'middle[1]', 'plate_1': 'seat_b.main',
                          'orange_juice': 'middle[2]', 'glass_1': 'seat_b.side'}
    with pytest.raises(ValueError):   # not both for the same meal
        kp.request(scene_of('V2'), 2, 1, inventory(scene_of('V2')), ['breakfast_1'], ['breakfast_1'])


def test_v9_alternative_checked_first():
    """Before the bread box and the cupboard are inspected, bread and cheese counts as possible for seat_c, but
    what it needs there is not checked yet: other_places says where the robot must look before it offers it."""
    scene = scene_of('V9')
    known = {o: s for o, s in inventory(scene).items() if scene['storage'][o]['place'] in ('fridge', 'oven', 'counter')}
    [p] = kp.request(scene, 3, 3, known)['problems']
    assert p['other_possible'] and p['short_name'] == 'cereal' and p['other_name'] == 'bread and cheese'
    assert p['other_unchecked'] == ['bread', 'plate_1', 'glass_1'] and p['other_places'] == ['bread_box', 'cabinet']
    [p] = planned('V9', 3, 3)['problems']   # everything checked
    assert p['other_possible'] and p['other_unchecked'] == [] and p['other_places'] == []
    [p] = planned('V4', 1, 1)['problems']   # no alternative (no bread): nothing to check
    assert not p['other_possible'] and p['other_places'] == [] and p['other_why'] == {'bread': 'missing'}


# ---------------------------------------------------------------------------------------- plans
CASES = [('V0', 1, 1, ()), ('V0', 2, 1, ()), ('V0', 4, 2, ()), ('V1', 2, 0, ()), ('V9', 3, 3, ()),
         ('V2', 2, 1, ('breakfast_1',)), ('V9', 3, 3, ('breakfast_1',))]


@pytest.mark.parametrize('variant,people,cereal,switches', CASES)
def test_every_plan_is_valid(variant, people, cereal, switches):
    scene = scene_of(variant)
    r = planned(variant, people, cereal, switches)
    check_plan(scene, r['actions'], r['items'], 'counter')
    assert r['conditions'] == ['perishables_last']
    assert r['cost'] == round(100 * sum(a.get('distance_m', 0) for a in r['actions']))
    assert r['engine'] == 'fast-downward' and r['serving']['optimal']


@pytest.mark.parametrize('start', ['counter', 'island', 'fridge', (2.45, 1.52)])
def test_inspection_tour_not_longer_than_list_order(start):
    scene = scene_of('V0')
    places = kp.request(scene, 4, 2)['places']
    r = kp.plan_inspection(scene, places, start)
    SOLVES.append(r)
    assert sorted(a['place'] for a in r['actions'] if a['action'] == 'inspect') == sorted(places)
    assert r['cost'] <= tour_length(scene, start, places)


def test_replanning_from_a_mid_run_state():
    scene = scene_of('V0')
    items = kp.request(scene, 4, 2)['items']
    on_island = {o: items[o] for o in ('bowl', 'bowl_2', 'bread')}
    inspected = ['fridge', 'oven', 'counter', 'bread_box', 'cabinet']
    r = kp.plan_serving(scene, items, 'cabinet', inspected, held='plate_1', on_island=on_island)
    SOLVES.append(r)
    assert [a['pddl'] for a in r['actions'][:2]] == ['(drive cabinet island)', '(set-down plate_1 seat_c-main)']
    assert r['actions'][0]['carrying'] == 'plate_1' and r['actions'][0]['label'] == 'the first plate'
    assert not [a for a in r['actions'] if a.get('object') in on_island or a['pddl'].startswith('(take-out plate_1')]
    check_plan(scene, r['actions'], items, 'cabinet', inspected, 'plate_1', on_island)
    # from a position between the standing poses (stopped in the aisle), the fridge not inspected yet
    r = kp.plan_serving(scene, items, (0.255, -0.15), inspected[1:], on_island=on_island)
    SOLVES.append(r)
    assert r['actions'][0]['from'] == 'here'
    check_plan(scene, r['actions'], items, (0.255, -0.15), inspected[1:], None, on_island)


def test_replan_without_a_lost_item():
    """V7: the cereal is gone when the robot wants to take it out (both bowls are on the island); the people
    go on without it: the rest (the milk) is served from the oven, every item keeping its spot."""
    scene = scene_of('V7')
    items = kp.request(scene, 2, 2)['items']
    on_island = {o: items[o] for o in ('bowl', 'bowl_2')}
    inspected = ['counter', 'oven', 'fridge']
    r = kp.replan(scene, items, ['breakfast_cereal'], 'oven', inspected, on_island=on_island)
    SOLVES.append(r['serving'])
    assert r['items'] == {o: s for o, s in items.items() if o != 'breakfast_cereal'} and r['dropped'] == ['breakfast_cereal']
    assert [a['pddl'] for a in r['actions']] == ['(drive oven fridge)', '(take-out milk fridge)',
                                                 '(drive fridge island)', '(set-down milk middle-0)']
    assert r['inspection']['actions'] == [] and r['battery_needed'] == r['serving']['battery_needed']
    check_plan(scene, r['actions'], r['items'], 'oven', inspected, None, on_island)
    # the dropped milk: nothing left to serve
    r = kp.replan(scene, {o: items[o] for o in ('bowl', 'milk')}, ['milk'], (0.0, 0.3), inspected,
                  on_island={'bowl': items['bowl']})
    assert r['actions'] == [] and r['items'] == {'bowl': items['bowl']}
    assert r['dropped'] == ['milk'] and r['dependents'] == {}


@pytest.mark.parametrize('lost_at', ['fridge', (0.3, 0.6)])
def test_replan_drops_what_depends_on_a_lost_item(lost_at):
    """R1 in the middle of a run: the orange juice is gone, dropped or expired before the glasses are on the island
    (here a plan without perishables last); the people go on without it, and the glasses are no longer brought.
    A glass already on the island stays there and is not dropped."""
    scene = scene_of('V0')
    items = kp.request(scene, 2, 0)['items']
    inspected = ['fridge', 'oven', 'counter', 'bread_box', 'cabinet']
    on_island = {o: items[o] for o in ('bread', 'plate_1')}
    r = kp.replan(scene, items, ['orange_juice'], lost_at, inspected, on_island=on_island)
    SOLVES.append(r['serving'])
    assert r['dropped'] == ['orange_juice', 'glass_1', 'glass_2']
    assert r['dependents'] == {'glass_1': 'orange_juice', 'glass_2': 'orange_juice'}
    assert r['items'] == {o: items[o] for o in ('bread', 'cheese', 'plate_1', 'plate_2')}
    assert not [a for a in r['actions'] if a.get('object', a.get('carrying', '')).startswith(('glass', 'orange'))]
    check_plan(scene, r['actions'], r['items'], lost_at, inspected, None, on_island)
    on_island['glass_1'] = items['glass_1']
    r = kp.replan(scene, items, ['orange_juice'], 'island', inspected, on_island=on_island)
    SOLVES.append(r['serving'])
    assert r['dropped'] == ['orange_juice', 'glass_2'] and r['items']['glass_1'] == items['glass_1']
    check_plan(scene, r['actions'], r['items'], 'island', inspected, None, on_island)
    # another item lost: nothing depends on it
    assert kp.dependents(scene, items, ['cheese']) == {}


def test_make_plan_compares_without_perishables_last():
    scene = scene_of('V0')
    r = kp.make_plan(scene, 4, 2, inventory(scene), compare_without=['perishables_last'])
    without = planned('V0', 4, 2, without=('perishables_last',))
    c = r['compared']
    SOLVES.extend([r['inspection'], r['serving'], c['serving']])
    assert c['without'] == ['perishables_last'] and c['serving']['conditions'] == []
    assert c['cost'] == without['cost'] <= r['cost'] and c['driving_m'] == c['cost'] / 100
    assert r['conditions'] == ['perishables_last'] and 'compared' not in planned('V0', 4, 2)
    tour_end = [a['place'] for a in r['inspection']['actions'] if a['action'] == 'inspect'][-1]
    check_plan(scene, c['serving']['actions'], r['items'], tour_end, r['places'], perishables_last=False)


@pytest.mark.parametrize('variant,people,cereal,switches', [('V0', 4, 2, ()), ('V0', 2, 1, ()), ('V0', 1, 1, ())])
def test_without_perishables_last_is_at_least_as_cheap(variant, people, cereal, switches):
    scene = scene_of(variant)
    with_it = planned(variant, people, cereal, switches)
    without = planned(variant, people, cereal, switches, without=('perishables_last',))
    assert without['conditions'] == [] and '(perishables-last)' not in without['serving']['problem']
    assert without['serving']['cost'] <= with_it['serving']['cost']
    check_plan(scene, without['actions'], without['items'], 'counter', perishables_last=False)


def test_actions_name_their_items():
    scene = scene_of('V0')
    actions = planned('V0', 4, 2)['serving']['actions']
    for a in actions:
        if a['action'] in ('take-out', 'set-down'):
            assert a['label'] == scene['display_names'][a['object']], a['pddl']
    # every drive to the island carries the item taken out before it; no drive away from it carries anything
    to_island = [(i, a) for i, a in enumerate(actions) if a['action'] == 'drive' and a['to'] == 'island']
    assert to_island and all(a['carrying'] == actions[i - 1]['object'] for i, a in to_island)
    assert not [a for a in actions if a['action'] == 'drive' and a['from'] == 'island' and 'carrying' in a]


def test_robot_at_the_nearest_standing_pose():
    """A position counts as the standing pose nearest to it (the cabinet's is 28 cm from the bread box's)."""
    scene = scene_of('V0')
    poses = scene['standing_poses']
    for name in poses:
        x, y = poses[name][:2]
        assert kp.robot_place(scene, (x + 0.05, y - 0.05)) == (name, None)
    assert kp.robot_place(scene, (0.0, 0.0)) == ('here', (0.0, 0.0))


def test_name_clash_check_is_on():
    """Unified Planning's check that no two things share a name is on (action set-down, type place)."""
    assert kp.up_modules()['env'].error_used_name


def test_battery_needed():
    scene = scene_of('V0')
    r = planned('V0', 4, 2)
    rates = scene['battery']
    expected = 1.2 * (r['driving_m'] * rates['per_metre'] + 22 * rates['per_handling'])
    assert r['handlings'] == 22 and r['battery_needed'] == pytest.approx(expected, abs=0.1)


def test_pyperplan_fallback(monkeypatch):
    scene = scene_of('V0')
    items = kp.request(scene, 2, 1)['items']
    monkeypatch.setattr(kp, 'SEARCH', 'no_such_search()')
    r = kp.plan_serving(scene, items, 'counter', ['fridge', 'oven', 'counter', 'bread_box', 'cabinet'])
    assert r['engine'] == 'pyperplan' and r['fallback_reason'].startswith('Fast Downward')
    check_plan(scene, r['actions'], items, 'counter', ['fridge', 'oven', 'counter', 'bread_box', 'cabinet'])


def test_each_solve_under_two_seconds():
    for variant, people, cereal, switches in CASES:
        planned(variant, people, cereal, switches)
    assert SOLVES
    slow = [(r['plan'], r['solve_time_s']) for r in SOLVES if r['solve_time_s'] >= 2.0]
    assert not slow, slow
