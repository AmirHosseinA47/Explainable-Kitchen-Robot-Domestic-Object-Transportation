#!/usr/bin/env python3
"""Lets the robot ask the people in the kitchen a question, and shows what the robot says.

    ros2 run kitchen_gazebo kitchen_interaction.py                     # terminal mode: you answer
    ros2 run kitchen_gazebo kitchen_interaction.py --ros-args -p answers_file:=/path/answers.yaml
    ros2 service call /kitchen/ask kitchen_interfaces/srv/Ask \\
        "{question_id: Q1, text: 'Which breakfast would you like?', options: ['1', '2'], timeout_s: 30}"

Serves /kitchen/ask (kitchen_interfaces/srv/Ask): question_id, text, options, timeout_s ->
answer (empty if none), answered. The question ids and their options are in config/scene.yaml
(`questions`); a request without options gets the ones listed there. Questions are asked one at a
time.
  - terminal mode (default): prints the question and its options and reads the answer from stdin,
    one line. It must be one of the options; case does not matter and a unique beginning is
    enough ("y" for yes). With no valid answer after timeout_s the question is unanswered.
  - script mode (parameter answers_file): a YAML mapping question id -> answer, answered at once;
    "silence" (or a question missing from the file) returns unanswered after timeout_s. A list
    answers the same question several times, in order; its last entry repeats. YAML reads
    unquoted yes/no as true/false; both are taken as "yes"/"no".
Every question and every answer goes out on /kitchen/answers (std_msgs/String, JSON):
    {"type": "question", "question_id", "text", "options", "timeout_s", "mode", "time"}
    {"type": "answer", "question_id", "answer", "answered", "waited_s", "mode", "time"}
Every message on /kitchen/robot_says (std_msgs/String, JSON with a "text" field for now) is printed.
"""
import json
import os
import queue
import sys
import threading
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from kitchen_interfaces.srv import Ask
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

RULE = '=' * 72


def as_text(value):
    """An answer from YAML as text: true/false (unquoted yes/no) -> 'yes'/'no'."""
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    return '' if value is None else str(value).strip()


def match(answer, options):
    """The option `answer` means (same text, case ignored, or the beginning of exactly one option),
    or None. Without options any non-empty answer counts."""
    answer = answer.strip()
    if not options:
        return answer or None
    low = answer.lower()
    exact = [o for o in options if o.lower() == low]
    if exact:
        return exact[0]
    start = [o for o in options if low and o.lower().startswith(low)]
    return start[0] if len(start) == 1 else None


class KitchenInteraction(Node):
    def __init__(self):
        super().__init__('kitchen_interaction')
        self.declare_parameter('answers_file', '')
        self.declare_parameter('default_timeout_s', 30.0)   # for a request with timeout_s <= 0
        share = get_package_share_directory('kitchen_gazebo')
        with open(os.path.join(share, 'config', 'scene.yaml')) as f:
            self.questions = yaml.safe_load(f).get('questions', {})
        path = self.get_parameter('answers_file').value
        self.script, self.script_used = None, {}
        if path:
            with open(os.path.expanduser(path)) as f:
                self.script = yaml.safe_load(f) or {}
            if not isinstance(self.script, dict):
                raise SystemExit(f'{path}: expected a mapping question id -> answer')
        self.mode = 'script' if self.script is not None else 'terminal'
        self.ask_lock = threading.Lock()
        self.lines = queue.Queue()
        self.stdin_open = True
        cb = ReentrantCallbackGroup()
        self.answers = self.create_publisher(String, '/kitchen/answers', 10)
        self.create_subscription(String, '/kitchen/robot_says', self.on_says, 10, callback_group=cb)
        self.create_service(Ask, '/kitchen/ask', self.on_ask, callback_group=cb)
        if self.mode == 'terminal':
            threading.Thread(target=self.read_stdin, daemon=True).start()
            note = '' if sys.stdin.isatty() else ' (stdin is not a terminal: answers come from what is piped in)'
            self.say(f'kitchen_interaction: terminal mode{note}. The robot\'s questions appear here; type the '
                     f'answer and press Enter.')
        else:
            self.say(f'kitchen_interaction: script mode, answers from {path}: '
                     + ', '.join(f'{k}: {v}' for k, v in self.script.items()))

    @staticmethod
    def say(text):
        print(text, flush=True)

    # ------------------------------------------------------------------ robot_says
    def on_says(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        if isinstance(data, dict) and 'text' in data:
            extra = {k: v for k, v in data.items() if k not in ('text', 'time')}
            self.say(f'ROBOT SAYS: {data["text"]}' + (f'   {json.dumps(extra)}' if extra else ''))
        else:
            self.say(f'ROBOT SAYS: {msg.data}')

    # ------------------------------------------------------------------ ask
    def publish(self, **fields):
        self.answers.publish(String(data=json.dumps({**fields, 'mode': self.mode, 'time': time.time()})))

    def on_ask(self, request, response):
        qid = request.question_id.strip()
        known = self.questions.get(qid)
        listed = [as_text(o) for o in (known or {}).get('options', [])]
        options = [o.strip() for o in request.options if o.strip()] or listed
        if known is None:
            self.get_logger().warning(f'question id "{qid}" is not in scene.yaml (known: {", ".join(self.questions)})')
        elif request.options and not {o.lower() for o in options} <= {o.lower() for o in listed}:
            # fewer is fine (Q1 offers 0 to the number of people); others are passed on with a warning
            self.get_logger().warning(f'{qid}: options {options} are not among scene.yaml\'s {listed}; using the request\'s')
        timeout = request.timeout_s if request.timeout_s > 0 else float(self.get_parameter('default_timeout_s').value)
        with self.ask_lock:
            t0 = time.monotonic()   # durations on the monotonic clock: WSL's wall clock can step (seen: 4 s back)
            self.publish(type='question', question_id=qid, text=request.text, options=options, timeout_s=timeout)
            self.say(f'\n{RULE}\nROBOT ASKS ({qid}): {request.text}\n  answer with one of: '
                     f'{" | ".join(options) if options else "(anything)"}   [no answer after {timeout:.0f} s]')
            if self.mode == 'script':
                answer = self.answer_from_script(qid, options, timeout)
            else:
                answer = self.answer_from_terminal(options, timeout)
            waited = time.monotonic() - t0
            self.say(f'  -> answer: {answer} (after {waited:.1f} s)' if answer is not None
                     else f'  -> no answer after {waited:.0f} s')
            self.say(RULE)
            self.publish(type='answer', question_id=qid, answer=answer or '', answered=answer is not None,
                         waited_s=round(waited, 2))
        response.answer, response.answered = answer or '', answer is not None
        return response

    def answer_from_script(self, qid, options, timeout):
        if qid not in self.script:
            self.get_logger().warning(f'{qid} is not in the answers file: silence')
            value = 'silence'
        else:
            value = self.script[qid]
            if isinstance(value, list):
                i = self.script_used.get(qid, 0)
                self.script_used[qid] = i + 1
                value = value[min(i, len(value) - 1)] if value else 'silence'
        value = as_text(value)
        if value.lower() == 'silence':
            self.say(f'  (script: silence for {timeout:.0f} s)')
            time.sleep(timeout)
            return None
        answer = match(value, options)
        if answer is None:
            self.get_logger().warning(f'{qid}: the script\'s answer "{value}" is not one of {options}; passed on as it is')
            answer = value
        self.say(f'  (script answers: {answer})')
        return answer

    def answer_from_terminal(self, options, timeout):
        while not self.lines.empty():   # what was typed while no question was open does not count
            self.lines.get_nowait()
        if not self.stdin_open:
            self.say('  (stdin is closed: nobody can answer here)')
        deadline = time.monotonic() + timeout
        print('> ', end='', flush=True)
        while True:
            left = deadline - time.monotonic()
            if left <= 0:
                print(flush=True)
                return None
            try:
                line = self.lines.get(timeout=min(left, 0.5))
            except queue.Empty:
                continue
            if not line.strip():
                print('> ', end='', flush=True)
                continue
            answer = match(line, options)
            if answer is not None:
                return answer
            self.say(f'  "{line.strip()}" is not one of: {" | ".join(options)}; please answer again '
                     f'({left:.0f} s left)')
            print('> ', end='', flush=True)

    def read_stdin(self):
        for line in sys.stdin:
            self.lines.put(line.rstrip('\r\n'))
        self.stdin_open = False


def main():
    rclpy.init()
    node = KitchenInteraction()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
