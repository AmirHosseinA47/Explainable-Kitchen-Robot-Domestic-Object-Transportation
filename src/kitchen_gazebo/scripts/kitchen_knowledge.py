#!/usr/bin/env python3
"""What the robot knows during a run: the static facts of config/scene.yaml and the run state.
Owned by the skills server (kitchen_skills.py), which updates it after the skills and publishes a
JSON snapshot on /kitchen/knowledge (transient local: a late subscriber gets the newest one).

Static facts: meals, storage places, table layout, display_names, kind_names, object kinds
(object_models) and dates (today, best-before dates). Run state:
  - inventory: per object one of
      unknown   not checked yet (the start)
      present   seen at its storage place (inspect) or taken out and good (take_out)
      missing   not at its storage place (inspect; take_out failing with item_gone)
      expired   taken out and past its best-before date (take_out)
  - robot: battery (whole percent) and the object in its hand
  - the chosen meal (skill choose_meal)
  - what is on the island, and at which spot (place / pick)

The class does not use ROS: it gets a `publish` function that takes the snapshot as JSON text.

    python3 kitchen_knowledge.py V5      # meal_status of every meal from the start knowledge
"""
import copy
import json
import os
import sys
import threading
import time

import yaml

STATUSES = ('unknown', 'present', 'missing', 'expired')
UNUSABLE = ('missing', 'expired')   # an object in this state cannot be served


def joined(parts):
    """'a', 'a and b', 'a, b and c'."""
    parts = list(parts)
    return parts[0] if len(parts) == 1 else ', '.join(parts[:-1]) + ' and ' + parts[-1]


class KitchenKnowledge:
    def __init__(self, scene, publish=None):
        """`scene`: scene.yaml with the variant applied (scene_variants.apply_variant). The inventory
        covers every object of the scenario (object_models), also those the variant leaves out:
        the robot does not know beforehand what is missing."""
        self.lock = threading.RLock()
        self.publish_fn = publish
        facts = scene.get('facts', {})
        self.static = {
            'meals': copy.deepcopy(scene.get('meals', {})),
            'storage': copy.deepcopy(scene.get('storage', {})),
            'table_layout': copy.deepcopy(scene.get('table_layout', {})),
            'display_names': dict(scene.get('display_names', {})),
            'kind_names': copy.deepcopy(scene.get('kind_names', {})),
            'object_kinds': dict(scene.get('object_models', {})),
            'dates': {'today': str(facts.get('today', '')),
                      'expiry': {k: str(v) for k, v in facts.get('expiry', {}).items()}},
        }
        self.variant = scene.get('variant', {}).get('name')
        objects = list(self.static['object_kinds']) or list(self.static['storage'])
        self.inventory = {o: {'status': 'unknown', 'by': None, 'time': None} for o in objects}
        self.robot = {'battery': int(round(float(facts.get('battery', 100)))), 'held': None}
        self.chosen_meal = None
        self.island = {}   # object -> spot name or [x, y]
        self.seq, self.last_change = 0, 'start'
        self.publish()

    # ------------------------------------------------------------------ names
    def name(self, obj):
        return self.static['display_names'].get(obj, f'the {obj}')

    def kind_name(self, kind, count=1):
        names = self.static['kind_names'].get(kind, {})
        return names.get('many' if count > 1 else 'one') or names.get('one') or kind

    def objects_of(self, kind):
        return [o for o, k in self.static['object_kinds'].items() if k == kind]

    # ------------------------------------------------------------------ updates
    def _changed(self, what):
        self.seq += 1
        self.last_change = what
        self.publish()

    def set_status(self, obj, status, by):
        """Sets an object's inventory status; publishes if it changed."""
        if status not in STATUSES:
            raise ValueError(f'unknown status "{status}" (known: {", ".join(STATUSES)})')
        with self.lock:
            entry = self.inventory.setdefault(obj, {'status': 'unknown', 'by': None, 'time': None})
            if entry['status'] == status:
                return
            entry.update(status=status, by=by, time=time.time())
            self._changed(f'{by}: {obj} {status}')

    def inspected(self, place, present, missing):
        """inspect: what is at a storage place and what is not."""
        with self.lock:
            for o in present:
                # An item already found expired stays expired when it is seen again.
                if self.inventory.get(o, {}).get('status') != 'expired':
                    self.set_status(o, 'present', f'inspect {place}')
            for o in missing:
                self.set_status(o, 'missing', f'inspect {place}')

    def taken_out(self, obj, expired):
        self.set_status(obj, 'expired' if expired else 'present', 'take_out')

    def gone(self, obj, by='take_out'):
        self.set_status(obj, 'missing', by)

    def set_robot(self, battery=None, held=...):
        """Battery (rounded to whole percent, so driving does not publish every centimetre) and the
        object in the hand (None: empty). Publishes only on a change."""
        with self.lock:
            changes = []
            if battery is not None and int(round(battery)) != self.robot['battery']:
                self.robot['battery'] = int(round(battery))
                changes.append(f'battery {self.robot["battery"]} %')
            if held is not ... and held != self.robot['held']:
                self.robot['held'] = held
                changes.append(f'holds {held or "nothing"}')
            if changes:
                self._changed('robot: ' + ', '.join(changes))

    def choose_meal(self, meal):
        with self.lock:
            if meal not in self.static['meals']:
                raise ValueError(f'unknown meal "{meal}" (known: {", ".join(self.static["meals"])})')
            if meal != self.chosen_meal:
                self.chosen_meal = meal
                self._changed(f'meal chosen: {meal}')

    def put_on_island(self, obj, spot):
        with self.lock:
            if self.island.get(obj) != spot:
                self.island[obj] = spot
                self._changed(f'{obj} set on the island at {spot}')

    def taken_from_island(self, obj):
        with self.lock:
            if obj in self.island:
                del self.island[obj]
                self._changed(f'{obj} taken from the island')

    # ------------------------------------------------------------------ queries
    def meal_status(self, meal):
        """What of `meal` (scene.yaml meals) the robot can serve, from what it knows now.

        Returns a dict: can_make (no main item is short), missing_main and missing_optional (per
        kind: how many are needed, how many are short and why: {object: missing / expired}),
        left_out (optional items that depend on a missing item, e.g. the glasses on the orange
        juice), unchecked (needed objects not checked yet; counted as there), serve (the objects
        that can be set: everything usable that is not left out), on_island, min_battery (the level
        the meal needs, scene.yaml) and a message."""
        with self.lock:
            if meal not in self.static['meals']:
                raise ValueError(f'unknown meal "{meal}" (known: {", ".join(self.static["meals"])})')
            spec = self.static['meals'][meal]

            def check(item):
                kind, need = item['object'], int(item.get('count', 1))
                objs = self.objects_of(kind) or [kind]
                status = {o: self.inventory.get(o, {}).get('status', 'unknown') for o in objs}
                usable = [o for o in objs if status[o] not in UNUSABLE]
                bad = {o: status[o] for o in objs if status[o] in UNUSABLE}
                return {'kind': kind, 'name': self.kind_name(kind, need), 'need': need,
                        'short': max(0, need - len(usable)), 'why': bad, 'usable': usable[:need],
                        'unchecked': [o for o in usable[:need] if status[o] == 'unknown'],
                        'per_person': bool(item.get('per_person', False)), 'requires': item.get('requires')}

            main = [check(i) for i in spec.get('main', [])]
            optional = [check(i) for i in spec.get('optional', [])]
            missing_main = [m for m in main if m['short']]
            missing_optional = [m for m in optional if m['short']]
            missing_kinds = {m['kind'] for m in missing_main + missing_optional}
            left_out = [m for m in optional if m['requires'] in missing_kinds and not m['short']]
            left_kinds = {m['kind'] for m in left_out}
            serve = [o for m in main + optional if m['kind'] not in left_kinds for o in m['usable']]
            unchecked = [o for m in main + optional if m['kind'] not in left_kinds for o in m['unchecked']]

            def short_text(m):
                expiry = self.static['dates']['expiry']
                return [f'{self.name(o)} has expired (best before {expiry.get(o, "?")})' if why == 'expired'
                        else f'{self.name(o)} is missing' for o, why in m['why'].items()]

            head = f'{meal} ({spec.get("name", meal)})'
            if missing_main:
                text = f'{head} cannot be made: ' + joined(t for m in missing_main for t in short_text(m))
            elif unchecked:
                text = f'{head} can be made as far as the robot knows: nothing it needs is known to be missing'
            else:
                text = f'{head} can be made: ' + joined(m['name'] for m in main) + ' are there'
            for m in missing_optional:
                text += f'; optional: {joined(short_text(m))}'
                deps = [d for d in left_out if d['requires'] == m['kind']]
                if deps:
                    text += f', so {joined(d["name"] for d in deps)} {"are" if len(deps) > 1 or deps[0]["need"] > 1 else "is"} left out too'
            if unchecked:
                text += f'; not checked yet: {joined(self.name(o) for o in unchecked)}'
            on_island = [o for o in serve if o in self.island]
            if on_island:
                text += f'; already on the island: {joined(self.name(o) for o in on_island)}'

            def out(m):
                return {'kind': m['kind'], 'name': m['name'], 'need': m['need'], 'short': m['short'], 'why': m['why']}

            return {'meal': meal, 'name': spec.get('name', meal), 'min_battery': spec.get('min_battery'),
                    'can_make': not missing_main,
                    'missing_main': [out(m) for m in missing_main],
                    'missing_optional': [out(m) for m in missing_optional],
                    'left_out': [{'kind': m['kind'], 'name': m['name'], 'need': m['need'], 'requires': m['requires']}
                                 for m in left_out],
                    'unchecked': unchecked, 'serve': serve, 'on_island': on_island,
                    'chosen': meal == self.chosen_meal, 'message': text}

    def snapshot(self):
        with self.lock:
            return {'seq': self.seq, 'time': time.time(), 'variant': self.variant, 'last_change': self.last_change,
                    'static': self.static, 'inventory': copy.deepcopy(self.inventory), 'robot': dict(self.robot),
                    'chosen_meal': self.chosen_meal, 'island': copy.deepcopy(self.island)}

    def publish(self):
        if self.publish_fn is not None:
            self.publish_fn(json.dumps(self.snapshot()))


def main():
    from scene_variants import apply_variant
    scene_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'scene.yaml')
    if not os.path.exists(scene_file):   # installed: lib/kitchen_gazebo -> share/kitchen_gazebo
        from ament_index_python.packages import get_package_share_directory
        scene_file = os.path.join(get_package_share_directory('kitchen_gazebo'), 'config', 'scene.yaml')
    with open(scene_file) as f:
        scene = apply_variant(yaml.safe_load(f), sys.argv[1] if len(sys.argv) > 1 else 'V0')
    knowledge = KitchenKnowledge(scene)
    for meal in knowledge.static['meals']:
        print(knowledge.meal_status(meal)['message'])


if __name__ == '__main__':
    main()
