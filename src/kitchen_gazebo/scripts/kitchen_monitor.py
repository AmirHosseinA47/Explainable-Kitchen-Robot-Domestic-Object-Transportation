#!/usr/bin/env python3
"""Watches a run of the behaviour tree and raises the explanation events: every explanation comes
from here, and without this node (kitchen_tasks.launch.py explain:=false) there are none.

    ros2 run kitchen_gazebo kitchen_monitor.py

Inputs:
  /kitchen_bt/step        what the tree is about to do and the result it expects (kitchen_bt_runner)
  /kitchen_skills/events  what happened: every skill answer with its result (kitchen_skills.py).
                          Failures carry "reason" and "object" there; variants V7 and V8 add
                          "variant" events with the object they removed or dropped.
  /kitchen/knowledge      what the robot knows (kitchen_knowledge.py): meals, kinds, the island
  /kitchen/answers        the questions to the people and their answers (kitchen_interaction.py)
Output: /kitchen/events (std_msgs/String, JSON)
    {"event_id", "time" (sim, s), "rule", "taxonomy_leaf", "facts"}
facts holds what a sentence about the event needs later: object and meal ids (scene.yaml), dates,
levels, the answer, and what is already on the island (set_items). For now each event is also said
as a placeholder on /kitchen/robot_says: {"level": "explanation", "event_id", "rule",
"text": "<rule>: <facts>"}.

Rules (set the table for two), each raised once per run:
  R1   the chosen meal can be made, an optional item is missing: it is left out
                                                               context-aware: autonomous action
  R2   a main item of the chosen meal is missing, the other meal can be made: it is offered (Q2)
                                                               context-aware: suggestion
  R3 / R4 / R5   Q2 answered yes / no / not at all (asked twice)   confirmation
  R6   both meals miss a main item                             disobedience: contextual condition
  R7a  an item is gone from its storage place (take_out: item_gone)   failure: user fault
  R7b  the carried item fell out of the hand (navigate: dropped)      failure: system error
  D1   a taken-out item has expired, so it is not served       disobedience: contextual condition
  D2   the battery is below what the chosen meal needs         disobedience: system condition

An event comes before the question that follows it (R2 before Q2, D2 before Q5, R7 before Q3, D1
before Q4): the skills server publishes a skill's event before it answers the tree, and before each
question (and at the end of the run) the runner calls /kitchen_monitor/sync (std_srvs/Trigger),
which answers with the ids of the events raised since the last call (message: JSON list), and
waits until they have arrived. A step whose t is smaller than the one before starts a new run (the
runner's t counts from its own start): the run's state starts afresh, the ids again from E1.
"""
import json
from datetime import date

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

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


def parse(text):
    """A JSON object from a message (or a params_json string); {} if it is none."""
    if isinstance(text, dict):
        return text
    try:
        data = json.loads(text or '{}')
    except ValueError:
        return {}
    return data if isinstance(data, dict) else {}


def objects_of(items):
    """The objects behind a meal_status list (missing_main, missing_optional): {object: missing / expired}."""
    return {o: why for item in items for o, why in (item.get('why') or {}).items()}


class KitchenMonitor(Node):
    def __init__(self):
        super().__init__('kitchen_monitor')
        reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.events = self.create_publisher(String, '/kitchen/events', reliable)
        self.says = self.create_publisher(String, '/kitchen/robot_says', 10)
        self.create_subscription(String, '/kitchen_bt/step', self.on_step, reliable)
        self.create_subscription(String, '/kitchen_skills/events', self.on_skill, reliable)
        self.create_subscription(String, '/kitchen/knowledge', self.on_knowledge, latched)
        self.create_subscription(String, '/kitchen/answers', self.on_answer, reliable)
        self.create_service(Trigger, '/kitchen_monitor/sync', self.on_sync)
        self.knowledge = {}
        self.new_run()
        self.get_logger().info('kitchen monitor: raising explanation events on /kitchen/events')

    def new_run(self):
        self.count = 0          # events raised in this run: E1, E2, ...
        self.unsynced = []      # ids raised since the last sync
        self.raised = set()     # (rule, key) of the events raised
        self.last_t = None      # t of the newest step
        self.expected = None    # the newest step: the skill the tree calls and the result it expects
        self.meal = None        # the chosen meal (choose_meal)
        self.status = {}        # meal -> its newest meal_status / choose_meal result
        self.lost = {}          # object -> variant event that removed or dropped it
        self.q2 = []            # the answers to Q2 in this run ('' for none)

    # ------------------------------------------------------------------ inputs
    def on_knowledge(self, msg):
        self.knowledge = parse(msg.data)

    def on_step(self, msg):
        step = parse(msg.data)
        t = step.get('t')
        if isinstance(t, (int, float)):
            if self.last_t is not None and t < self.last_t:
                self.new_run()
            self.last_t = t
        self.expected = step

    def on_skill(self, msg):
        event = parse(msg.data)
        skill, ok, result = event.get('skill'), bool(event.get('success')), parse(event.get('result'))
        params = parse(event.get('params'))
        expected = None
        if self.expected and self.expected.get('skill') == skill:
            expected, self.expected = self.expected.get('expected'), None
        if skill == 'variant':
            for how in ('removed', 'dropped'):
                if result.get(how):
                    self.lost[result[how]] = {'how': how, 'message': event.get('message', '')}
        elif skill in ('choose_meal', 'meal_status') and ok:
            self.on_meal_status(skill, result)
        elif skill == 'battery' and ok:
            self.check_battery(result)
        elif skill == 'take_out':
            self.check_take_out(ok, params, result, expected)
        elif skill == 'navigate' and not ok and result.get('reason') == 'dropped':
            self.raise_event('R7b', result.get('object'), {
                'object': result.get('object'), 'to': params.get('to'), 'position': result.get('position'),
                'on_floor': result.get('on_floor'), 'upright': result.get('upright'),
                'off_routes': result.get('off_routes'), 'variant': self.lost.get(result.get('object'), {}).get('how'),
                'expected': expected})

    def on_answer(self, msg):
        answer = parse(msg.data)
        if answer.get('type') != 'answer' or answer.get('question_id') != 'Q2':
            return
        text = answer.get('answer', '') if answer.get('answered') else ''
        self.q2.append(text)
        facts = {'question_id': 'Q2', 'answer': text or None, 'asked': len(self.q2)}   # offered: other_meal
        if text == 'yes':
            self.raise_event('R3', None, facts)
        elif text:   # the tree takes every answer but yes as no
            self.raise_event('R4', None, facts)
        elif self.q2[-2:] == ['', '']:   # not answered twice: the tree ends the run
            self.raise_event('R5', None, facts)

    def on_sync(self, _request, response):
        response.success, response.message = True, json.dumps(self.unsynced)
        self.unsynced = []
        return response

    # ------------------------------------------------------------------ rules
    def on_meal_status(self, skill, status):
        meal = status.get('meal')
        if skill == 'choose_meal':
            self.meal = meal
        self.status[meal] = status
        if meal == self.meal:
            self.check_optional(status)
        else:
            self.check_other_meal(status)

    def check_optional(self, status):
        """R1: the chosen meal can be made, but an optional item is missing: it is left out, and with it
        the items that need it (the glasses without the orange juice)."""
        missing = objects_of(status.get('missing_optional', []))
        if not status.get('can_make') or not missing:
            return
        kinds = self.knowledge.get('static', {}).get('object_kinds', {})
        left_out = [o for item in status.get('left_out', []) for o in
                    ([o for o, k in kinds.items() if k == item.get('kind')] or [item.get('kind')])]
        self.raise_event('R1', (self.meal, tuple(missing)), {
            'missing': list(missing), 'why': missing, 'left_out': left_out})

    def check_other_meal(self, other):
        """The other meal's status after a main item of the chosen one was found missing: R2 if it can
        be made (the robot offers it, Q2), R6 if it cannot either."""
        chosen = self.status.get(self.meal)
        if not chosen or chosen.get('can_make'):
            return
        missing = objects_of(chosen.get('missing_main', []))
        facts = {'missing': list(missing), 'why': missing}
        if other.get('can_make'):   # the offered meal is other_meal; it may lack optional items
            optional = objects_of(other.get('missing_optional', []))
            self.raise_event('R2', (self.meal, other.get('meal')), {**facts, 'other_missing_optional': list(optional)})
        else:
            other_missing = objects_of(other.get('missing_main', []))
            self.raise_event('R6', (self.meal, other.get('meal')), {
                **facts, 'other_missing': list(other_missing), 'other_why': other_missing})

    def check_battery(self, result):
        """D2: the battery is below the level the chosen meal needs (scene.yaml meals: min_battery)."""
        need = (self.status.get(self.meal) or {}).get('min_battery')
        if need is None and self.meal:
            need = self.knowledge.get('static', {}).get('meals', {}).get(self.meal, {}).get('min_battery')
        level = result.get('level')
        if isinstance(level, (int, float)) and isinstance(need, (int, float)) and level < need:
            self.raise_event('D2', self.meal, {'battery': level, 'min_battery': need, 'low': result.get('low')})

    def check_take_out(self, ok, params, result, expected):
        """R7a: the item is not at its storage place (any more); D1: it is past its best-before date."""
        name = result.get('object') or params.get('object')
        if not ok and result.get('reason') == 'item_gone':
            self.raise_event('R7a', name, {
                'object': name, 'place': result.get('place'),
                'seen_at_inspection': result.get('seen_at_inspection'),
                'variant': self.lost.get(name, {}).get('how'), 'expected': expected})
        elif ok and result.get('expired'):
            days = None
            try:
                days = (date.fromisoformat(result['today']) - date.fromisoformat(result['expiry'])).days
            except (KeyError, TypeError, ValueError):
                pass
            self.raise_event('D1', name, {
                'object': name, 'expiry': result.get('expiry'), 'today': result.get('today'),
                'days_past': days, 'expected': expected})

    # ------------------------------------------------------------------ events
    def other_meal(self):
        meals = list(self.knowledge.get('static', {}).get('meals', {})) or list(self.status)
        others = [m for m in meals if m != self.meal]
        return others[0] if self.meal and len(others) == 1 else None

    def raise_event(self, rule, key, facts):
        """Publishes the event (once per run for the same rule and key) and its placeholder sentence."""
        if (rule, key) in self.raised:
            return
        self.raised.add((rule, key))
        self.count += 1
        event_id = f'E{self.count}'
        facts = {**facts, 'meal': self.meal, 'other_meal': self.other_meal(),
                 'set_items': list(self.knowledge.get('island', {}))}
        event = {'event_id': event_id, 'time': round(self.get_clock().now().nanoseconds / 1e9, 3),
                 'rule': rule, 'taxonomy_leaf': LEAVES[rule], 'facts': facts}
        self.events.publish(String(data=json.dumps(event)))
        self.says.publish(String(data=json.dumps({'level': 'explanation', 'event_id': event_id, 'rule': rule,
                                                  'text': f'{rule}: {json.dumps(facts)}'})))
        self.unsynced.append(event_id)
        self.get_logger().info(f'{event_id} {rule} ({LEAVES[rule]}): {json.dumps(facts)}')


def main():
    rclpy.init()
    node = KitchenMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
