#!/usr/bin/env python3
"""Watches a run of the behaviour tree and raises the explanation events: every explanation comes
from here, and without this node (kitchen_tasks.launch.py explain:=false) there are none.

    ros2 run kitchen_gazebo kitchen_monitor.py

Inputs:
  /kitchen_bt/step        what the tree is about to do and the result it expects (kitchen_bt_runner)
  /kitchen_skills/events  what happened: every skill answer with its result (kitchen_skills.py), among
                          them the task planner's (make_plan: seats, problems, left_out, battery_needed).
                          Failures carry "reason" and "object" there; variants V7 and V8 add
                          "variant" events with the object they removed or dropped.
  /kitchen/knowledge      what the robot knows (kitchen_knowledge.py): meals, kinds, the island
  /kitchen/answers        the questions to the people and their answers (kitchen_interaction.py)
Output: /kitchen/events (std_msgs/String, JSON)
    {"event_id", "time" (sim, s), "level", "rule", "taxonomy_leaf", "facts"}
level is "explanation" for the rules below and "status" for PLAN and REPLAN, which have no taxonomy leaf
(null). facts holds what a sentence about the event needs later: object and meal ids (scene.yaml), the seats
of the people concerned, dates, levels, the answer, and what is already on the island (set_items). For now
each event is also said as a placeholder on /kitchen/robot_says: {"level", "event_id", "rule",
"text": "<rule>: <facts>"}.

Rules (breakfast), each raised once per run for the same meal or object. R1, R2 and R6 come from the plan
of the table (make_plan with purpose "plan"); the trial plans (check), the battery plan and the replans
raise none. R2, R4 and R6 name the problem (kind: meal_missing or not_enough), how many people it
affects (affected) and their seats.
  R1   a meal is served, an optional item is missing: it is left out (and what needs it)
                                                               context-aware: autonomous action
  R2   people cannot have the meal they wanted (a main item missing or too few), the other meal
       can be made for them and what it needs has been checked: it is offered (Q2)
                                                               context-aware: suggestion
  R3 / R4 / R5   Q2 answered yes / no / not at all (asked twice)   confirmation
  R6   people cannot have the meal they wanted and the other meal cannot be made for them either:
       they get nothing                                        disobedience: contextual condition
  R7a  an item is gone from its storage place (take_out: item_gone)   failure: user fault
  R7b  the carried item fell out of the hand (navigate: dropped)      failure: system error
  D1   a taken-out item has expired, so it is not served       disobedience: contextual condition
  D2   the battery is below what the whole run needs (make_plan with purpose "battery", as if every
       object were there)                                      disobedience: system condition
Status events (level status, no leaf), from the plan steps of the tree (/kitchen_bt/step):
  PLAN    the plan the robot carries out (step "plan"): the people, the meal per seat, the inspection order
          (the planner's tours the robot carried out), the serving actions in order, the items and their
          spots, cost, engine and solving time, the conditions applied (perishables last) and the
          perishables, what is left out, and the cost of the same plan without "perishables last"
          (make_plan's compared plan), so an explanation can say what keeping them cold costs
  REPLAN  the plan made again (step "replan"): its reason (R7a, R7b or D1), what was dropped (the lost
          item and the items that depend on it) and the new plan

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
STATUS = ('PLAN', 'REPLAN')   # status events: no taxonomy leaf
# A replan's reason (the tree's PublishPlan `why`: "<what happened>: <object>") -> the rule of the loss.
LOSSES = {'item_gone': 'R7a', 'dropped': 'R7b', 'expired': 'D1'}


def parse(text):
    """A JSON object from a message (or a params_json string); {} if it is none."""
    if isinstance(text, dict):
        return text
    try:
        data = json.loads(text or '{}')
    except ValueError:
        return {}
    return data if isinstance(data, dict) else {}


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
        self.request = {}       # the people's answers: people, cereal (newest make_plan with a request)
        self.battery_needed = None   # what the whole run needs (make_plan, purpose battery)
        self.offered = None     # the problem whose people were offered the other meal (R2), for Q2
        self.lost = {}          # object -> variant event that removed or dropped it
        self.q2 = {}            # meal offered -> the answers to Q2 for it ('' for none)
        self.inspection = []    # the places of the planner's inspection tours the tree carries out, in order
        self.replans = 0        # REPLAN events so far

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
        if step.get('skill') == 'plan':
            self.plan_published(parse(step.get('params')).get('plan'))
        elif step.get('skill') == 'replan':
            self.replanned(parse(step.get('params')))
        else:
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
        elif skill == 'make_plan' and ok:
            self.on_plan(result)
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
        offer = self.offered or {}
        meal = offer.get('meal')
        answers = self.q2.setdefault(meal, [])
        answers.append(text)
        facts = {'question_id': 'Q2', 'answer': text or None, 'asked': len(answers), 'meal': meal,
                 'other_meal': offer.get('other_meal'), 'people': offer.get('people', [])}
        if text == 'yes':
            self.raise_event('R3', meal, facts)
        elif text:   # the tree takes every answer but yes as no
            self.raise_event('R4', meal, {**facts, **self.affected(offer)})
        elif answers[-2:] == ['', '']:   # not answered twice: the tree ends the run
            self.raise_event('R5', meal, facts)

    def on_sync(self, _request, response):
        response.success, response.message = True, json.dumps(self.unsynced)
        self.unsynced = []
        return response

    # ------------------------------------------------------------------ rules
    def on_plan(self, plan):
        """A plan of the task planner: the battery the run needs (purpose battery), or the plan of the table
        (purpose plan): R6, R2 and R1 from its problems and the optional items it leaves out."""
        purpose = plan.get('purpose')
        if 'people' in plan:
            self.request = {'people': plan.get('people'), 'cereal': plan.get('cereal')}
        if purpose == 'battery':
            self.battery_needed = plan.get('battery_needed')
        # The tree carries out the inspection tour of the battery plan (after a charge: of the plan from the
        # charger) and then those of the trial plans (check): together the inspection order.
        if purpose in ('battery', 'inspection'):
            self.inspection = self.tour(plan)
        elif purpose == 'check':
            self.inspection += [p for p in self.tour(plan) if p not in self.inspection]
        if purpose != 'plan':
            return
        for problem in plan.get('problems', []):
            meal = problem.get('meal')
            facts = {'meal': meal, 'other_meal': problem.get('other_meal'), 'people': problem.get('people', []),
                     'kind': problem.get('kind'), 'missing': problem.get('missing', []), 'why': problem.get('why', {}),
                     'short': problem.get('short'), **self.affected(problem)}
            if not problem.get('other_possible'):
                self.raise_event('R6', meal, {**facts, 'other_missing': problem.get('other_missing', []),
                                              'other_why': problem.get('other_why', {})})
            elif not (problem.get('other_places') or problem.get('switched') or problem.get('declined')):
                self.offered = problem
                self.raise_event('R2', meal, facts)
        self.check_left_out(plan)

    def check_left_out(self, plan):
        """R1: a meal is served, but an optional item is missing: it is left out, and with it the items that
        need it (the glasses without the orange juice)."""
        kinds = self.knowledge.get('static', {}).get('object_kinds', {})
        by_meal = {}
        for item in plan.get('left_out', []):
            by_meal.setdefault(item.get('meal'), []).append(item)
        for meal, items in by_meal.items():
            missing = [i.get('kind') for i in items if i.get('reason') == 'missing']
            why = {o: w for i in items if i.get('reason') == 'missing' for o, w in (i.get('why') or {}).items()}
            # the objects the meal would have used (two of the four glasses); every object of the kind if the
            # result does not say
            left_out = [o for i in items for o in
                        (i.get('objects') or [o for o, k in kinds.items() if k == i.get('kind')] or [i.get('kind')])]
            people = sorted({s for i in items for s in i.get('people', [])})
            self.raise_event('R1', (meal, tuple(missing)), {
                'meal': meal, 'missing': missing, 'why': why, 'left_out': left_out, 'people': people})

    def check_battery(self, result):
        """D2: the battery is below what the whole run needs (make_plan, purpose battery)."""
        need, level = self.battery_needed, result.get('level')
        if isinstance(level, (int, float)) and isinstance(need, (int, float)) and level < need:
            self.raise_event('D2', None, {'battery': level, 'battery_needed': need, 'low': result.get('low'),
                                          **self.request})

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

    @staticmethod
    def affected(problem):
        """R2, R4, R6: the problem's kind (meal_missing, not_enough), how many people it affects, their seats."""
        seats = list(problem.get('people', []))
        return {'kind': problem.get('kind'), 'affected': len(seats), 'seats': seats}

    @staticmethod
    def tour(plan):
        """The places of a make_plan result's inspection tour, in order (its first inspection.actions actions)."""
        n = (plan.get('inspection') or {}).get('actions', 0)
        return [a.get('place') for a in plan.get('actions', [])[:n] if a.get('action') == 'inspect']

    @staticmethod
    def plan_facts(plan):
        """What PLAN and REPLAN tell about a plan: the serving actions in order, the items and their spots,
        cost, engine, solving time, the conditions applied and the battery it needs."""
        n = (plan.get('inspection') or {}).get('actions', 0)
        return {'serving': [a.get('pddl') for a in plan.get('actions', [])[n:]], 'items': plan.get('items', {}),
                'cost': plan.get('cost'), 'cost_unit': 'cm driven', 'engine': plan.get('engine'),
                'solve_time_s': plan.get('solve_time_s'), 'conditions': plan.get('conditions', []),
                'battery_needed': plan.get('battery_needed')}

    def plan_published(self, plan):
        """PLAN: the plan the robot is about to carry out (the tree's step "plan", once per run)."""
        plan = parse(plan)
        expiry = self.knowledge.get('static', {}).get('dates', {}).get('expiry', {})
        compared = plan.get('compared') or {}
        without = compared.get('cost') if 'perishables_last' in compared.get('without', []) else None
        cost = plan.get('cost')
        self.raise_event('PLAN', None, {
            'people': plan.get('people'), 'cereal': plan.get('cereal'),
            'seats': {s.get('seat'): s.get('meal') for s in plan.get('seats', [])},
            'switched': [s.get('seat') for s in plan.get('seats', []) if s.get('switched')],
            'inspection': self.inspection + [p for p in self.tour(plan) if p not in self.inspection],
            **self.plan_facts(plan),
            'perishables': [o for o in plan.get('items', {}) if o in expiry],
            'left_out': plan.get('left_out', []),
            'cost_without_perishables_last': without,
            'perishables_last_costs': cost - without if isinstance(cost, (int, float)) and without is not None else None})

    def replanned(self, params):
        """REPLAN: the rest of the plan made again after a loss (the tree's step "replan"; its reason in words,
        "item_gone: <object>", "dropped: ..." or "expired: ...")."""
        plan = parse(params.get('plan'))
        why = params.get('reason') or ''
        how, _, name = why.partition(':')
        name = name.strip()
        rule = LOSSES.get(how.strip()) or next((r for r in ('R7a', 'R7b', 'D1') if (r, name) in self.raised), None)
        dependents = plan.get('dependents') or {}
        dropped = plan.get('dropped', [])
        self.replans += 1
        self.raise_event('REPLAN', self.replans, {
            'reason': rule, 'why': why, 'lost': [o for o in dropped if o not in dependents], 'dependents': dependents,
            'dropped': dropped, **self.plan_facts(plan)})

    # ------------------------------------------------------------------ events
    def raise_event(self, rule, key, facts):
        """Publishes the event (once per run for the same rule and key) and its placeholder sentence."""
        if (rule, key) in self.raised:
            return
        self.raised.add((rule, key))
        self.count += 1
        event_id = f'E{self.count}'
        facts = {**facts, 'set_items': list(self.knowledge.get('island', {}))}
        level = 'status' if rule in STATUS else 'explanation'
        event = {'event_id': event_id, 'time': round(self.get_clock().now().nanoseconds / 1e9, 3), 'level': level,
                 'rule': rule, 'taxonomy_leaf': LEAVES.get(rule), 'facts': facts}
        self.events.publish(String(data=json.dumps(event)))
        self.says.publish(String(data=json.dumps({'level': level, 'event_id': event_id, 'rule': rule,
                                                  'text': f'{rule}: {json.dumps(facts)}'})))
        self.unsynced.append(event_id)
        self.get_logger().info(f'{event_id} {rule} ({LEAVES.get(rule) or level}): {json.dumps(facts)}')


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
