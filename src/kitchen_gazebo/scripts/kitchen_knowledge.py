#!/usr/bin/env python3
"""What the robot knows during a run: the static facts of config/scene.yaml and the run state.
Owned by the skills server (kitchen_skills.py), which updates it after the skills and publishes a
JSON snapshot on /kitchen/knowledge (transient local: a late subscriber gets the newest one).

Static facts: meals, storage places, table layout, display_names, kind_names, object kinds
(object_models) and dates (today, best-before dates). Run state:
  - inventory: per object one of
      unknown   not checked yet (the start)
      present   seen at its storage place (inspect) or taken out and good (take_out)
      missing   not at its storage place (inspect; take_out failing with item_gone; navigate: it fell
                out of the hand on the way)
      expired   taken out and past its best-before date (take_out)
  - robot: battery (whole percent) and the object in its hand
  - what is on the island, and at which spot (place / pick)

The class does not use ROS: it gets a `publish` function that takes the snapshot as JSON text.

    python3 kitchen_knowledge.py V5      # the snapshot at the start of a run in that variant
"""
import copy
import json
import os
import sys
import threading
import time

import yaml

STATUSES = ('unknown', 'present', 'missing', 'expired')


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
        self.island = {}   # object -> spot name or [x, y]
        self.seq, self.last_change = 0, 'start'
        self.publish()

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

    def snapshot(self):
        with self.lock:
            return {'seq': self.seq, 'time': time.time(), 'variant': self.variant, 'last_change': self.last_change,
                    'static': self.static, 'inventory': copy.deepcopy(self.inventory), 'robot': dict(self.robot),
                    'island': copy.deepcopy(self.island)}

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
    print(json.dumps(knowledge.snapshot(), indent=1))


if __name__ == '__main__':
    main()
