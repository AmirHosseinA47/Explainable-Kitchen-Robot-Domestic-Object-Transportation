# Explainable Kitchen Robot — Domestic Object Transportation

Course project for **Explainable Cyber-Physical Systems** (Carl von Ossietzky Universität Oldenburg,
WS 2026/27).

## What this project is about

A mobile robot sets the table in a kitchen: it takes the milk out of the fridge and the cereal and a
bowl out of drawers, carries them to the kitchen island and sets them down there, or clears the
table again. Robots like
this make many decisions on their own (where to stand, where to look, what to do after a failure),
and people watching them often cannot tell what the robot is doing or why.

The goal of the project is to make the robot **explainable**: to find out which explanations are needed,
for whom and in which situations, and to let the robot give them, so that people understand it and
trust it as much as it deserves. The work follows four steps:

1. **Exemplar and scenario** : the *Domestic Object Transportation* lab of the AICOR Virtual Research
   Building (University of Bremen): a PR2 robot in the IAI kitchen, action core *Transporting*,
   specialisations *setting the table* and *cleaning the table*.
2. **Explainability requirements**: derived with a requirements-engineering process: stakeholders
   (users, people sharing the kitchen, developers), guiding questions, requirements and design decisions.
3. **Situations that need explanations**: classified with the taxonomy of explanation needs
   (context-aware behaviour, failure, disobedience) and filtered by complexity, cost and occurrence.
4. **Implementation and evaluation**: an explanation layer on top of the robot's task plan, evaluated
   with a small user study.

This repository contains the **simulation the explanations are built on**: a Gazebo / ROS 2 version
of the exemplar. The original lab runs in remote Jupyter notebooks with a kinematic simulation, where
the robot jumps between poses and can move through furniture. Here the same kitchen, objects and task
run with real physics and real navigation, and every robot action reports what happened and why. For
*breakfast for 1 to 4 people* it also raises the explanation events: when an explanation is needed, by
which rule, and the facts it needs, and status events about the plan the robot follows (the wording of
the explanations comes later).

## What the simulation does

- **Kitchen and robot:** the lab's IAI kitchen model and the lab's PR2 model in Gazebo Harmonic.
- **Scene:** the robot starts outside the kitchen, behind its east wall, and drives in through the
  entrance, which is widened so the PR2 fits. The milk starts in the fridge, the cereal in the
  drawer under the oven and the bowl in the top drawer under the counter. For breakfast for up to
  four people there are more objects: three more bowls (the same drawer), bread (on the
  counter's bread box spot), cheese and orange juice (fridge), four plates and four glasses (the
  cupboard right of the oven), and a charging station by the wall west of the entrance. A stack of boxes stands outside against the wall next to
  the entrance (not on the robot's map; the laser sees it). Four chairs stand at the long sides of
  the island, and a person stands in the kitchen (not moving).
- **Navigation:** Nav2 drives the robot between the fridge, the sink counter, the oven and the
  kitchen island on a map generated from the kitchen model.
- **Perception:** A simulated head camera detects an object when it is inside the camera's field of view.
- **Carrying:** The robot does not grasp, and its arms stay parked. About 4 seconds after it has seen
  an object within reach, the object moves from the counter into the left hand (just below the
  gripper), as in the lab's plan, which uses the left arm for everything. At the goal, about 4 seconds after
  arriving, the object moves from the hand onto the surface, upright, after the robot has checked
  that the goal is within reach and free. One simulation assumption: the named island spots of
  `table_layout` (four seats and five middle spots, `config/scene.yaml`) are all set from the
  island's south end, so for them the 0.85 m reach is not enforced (in front of the robot, height
  and free still are); every other goal must be within reach. Taking and setting down are pose changes in the simulator,
  not physics; in the hand a fixed joint holds the object while the robot drives. The result is
  checked against the object's goal (5 cm tolerance). Grasping with the arms is not needed for the
  project.
- **Taking out and putting away:** The robot cannot open doors or drawers. It stands in front of the
  fridge or drawer for 10 s (the time to open it, take the object out and close it), then the object
  appears in its hand; putting away is the reverse. Doors and drawers stay closed.

Latest results (time from the start of the behaviour tree to its end, wall clock):

| Scenario | Result | Time | Distance of milk/cereal / bowl from their goals |
|----------|--------|------|---------------------------------------------------|
| set the table (outside → fridge / drawers → counter → island), fresh start | success | 261 s | 0.0 / 0.1 / 0.2 cm |
| clean the table (island → sink / drawer / fridge), right after the set run | success | 138 s | 0.0 / 0.1 / 0.2 cm |
| breakfast, V0, 2 people, 1 cereal | success: one cereal place, one bread and cheese place (8 items) | 566 s | 0.0-0.2 cm |
| breakfast, V0, 4 people, 2 cereal (AT12) | success: all 11 items in the planner's order, perishables last | 652 s | 0.0-0.2 cm |
| breakfast, V9, 3 people, 3 cereal, Q2 yes (AT13) | success: two bowls for cereal; the third person offered and given bread and cheese (R2, R3; 9 items) | 536 s | 0.0-0.2 cm |
| breakfast, V7, 2 people, 2 cereal, Q3 yes (AT9) | success: the cereal is gone (R7a), the rest replanned: two bowls and the milk | 253 s | 0.0-0.2 cm |
| breakfast, the acceptance tests AT1 to AT14 | 14 of 14 pass | 118-652 s each | see [Acceptance tests](#acceptance-tests) |

(The set run includes 30 s of standing in front of the fridge and drawers and the drive in from
outside, the clean run 20 s in front of the fridge and the drawer; both include the 4 s waits before
each object moves.)

Typical explanations when something is not possible (each is the skill's own answer):

- *"the milk has not been seen yet; the robot must detect it before taking it"*
- *"the left hand already holds the milk; the robot carries one object at a time"*
- *"the goal spot on the counter is occupied: the bowl stands 0 cm from it; the milk would touch it"*
- *"the goal (-1.40, 1.20) on the island is 1.27 m from the robot centre, beyond its 0.85 m reach (0.42 m too
  far; the robot must stand closer)."*

## How to run it

### Requirements

- Ubuntu 24.04 (native or WSL 2 on Windows) with a graphics driver that supports OpenGL
- ROS 2 Jazzy and Gazebo Harmonic
- About 8 GB RAM; a run of the behaviour tree takes 2–8 minutes

Install the dependencies once:

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-behaviortree-cpp python3-colcon-common-extensions python3-numpy python3-yaml python3-pip \
                 qtbase5-dev qtdeclarative5-dev qml-module-qtquick2 qml-module-qtquick-controls2 qt5ct
```

### Quick start

```bash
git clone https://github.com/AmirHosseinA47/Explainable-Kitchen-Robot-Domestic-Object-Transportation.git
cd Explainable-Kitchen-Robot-Domestic-Object-Transportation
bash run_demo.sh set      # build, start the simulation, set the table
```

`run_demo.sh` builds the workspace, starts Gazebo, Nav2, RViz and the robot skills, and then runs the
behaviour tree. Press Enter at the end to stop the simulation. To clear the table instead, run
`bash run_demo.sh clean` (the objects must be on the island, e.g. after a `set` run in the same
simulation; see the step-by-step commands below). *Breakfast* asks the people questions, so it is
started step by step (below).

### Step by step

Build once, then use a new terminal for each command (each terminal needs the two `source` lines):

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

```bash
# Terminal 1: simulation + Nav2 + robot skills (wait for "kitchen skills ready")
ros2 launch kitchen_gazebo kitchen_tasks.launch.py
#   variant:=V0..V9   a scene variant for breakfast (see "Scene variants"; default V0)
#   explain:=false    no explanations (kitchen_monitor.py is not started; default true)

# Terminal 2: the behaviour tree
ros2 run kitchen_bt kitchen_bt_runner --scenario set      # then: --scenario clean
#   --groot   also stream the tree live to Groot2 (port 1667)
ros2 run kitchen_bt kitchen_bt_runner --scenario breakfast --answers my_answers.yaml
#   --answers FILE   starts kitchen_interaction.py in script mode with these answers (see below);
#                    without it, answer in terminal 3 (kitchen_interaction.py, terminal mode)
#   --scenario set_for_two   the former name: runs breakfast (logs named breakfast_<time>)
```

Other entry points:

```bash
ros2 launch kitchen_gazebo kitchen_sim.launch.py              # only the robot in the kitchen
ros2 launch kitchen_gazebo kitchen_sim.launch.py gui:=false   # same, without the Gazebo window
ros2 launch kitchen_gazebo kitchen_nav.launch.py              # simulation + Nav2 ("2D Goal Pose" in RViz)
ros2 run kitchen_gazebo nav_test.py --rounds 2                # drive counter <-> island and log it
ros2 run kitchen_gazebo skills_demo.py --scenario set         # the same task without the behaviour tree
```

Call a single robot skill (skills: `state`, `park_arms`, `move_torso`, `navigate`, `look_at`,
`detect`, `pick`, `place`, `take_out`, `put_away`, `inspect`, `battery`, `charge`, `object_pose`,
`make_plan`):

```bash
ros2 service call /kitchen_skills/execute kitchen_interfaces/srv/Skill \
  "{skill: navigate, params_json: '{\"to\": \"counter\"}'}"
```

Skills for *breakfast* (positions and rates in `config/scene.yaml`):

| Skill | Parameters | What it does |
|-------|------------|--------------|
| `inspect` | `place`: fridge, oven, counter, bread_box, cabinet | drives to the place (not if the robot already stands there), looks into it for 3 s, returns `present` and `missing` (objects kept there that are not at their storage pose) |
| `take_out` | `object` | as before; also returns `perishable`, `expired` (best-before date before `facts: today`) and `expiry`; fails with reason `item_gone` if the object is not at its storage pose |
| `place` | `object` and `spot`: seat_a.main, seat_a.side, ... seat_d.main, seat_d.side, middle[0] ... middle[4] (island) or set_aside (counter); or `x`, `y`, `surface` as before | sets the carried object down there; at the island spots without the 0.85 m reach limit (`reach_limit: false` in the result) |
| `battery` | none | the simulated battery: `level` (percent), `low`, distance driven and objects handled since the start or the last charge |
| `charge` | none | drives to the charging station (standing pose `charger`, by the wall west of the entrance), charges (0.3 s per percent) and sets the level to 100 |

The battery starts at the variant's `facts: battery` and drains 0.7 % per metre driven and 1 % per
object taken out, put away, picked up or set down, about half a battery for breakfast_2 with all its
items. At 0 % only `charge` works. Failures the behaviour tree reacts to carry a reason code at the
start of the message and in the result, where the tree reads it (`{"reason": "item_gone", "object":
"breakfast_cereal", ...}`): `item_gone` (take_out), `dropped` (navigate, the carried object fell out
of the hand) and `battery_empty`. Variants V7 and V8 bring the first two about (see
[Scene variants](#scene-variants)).

`navigate` answers only once the odometry says the base has stopped (at most 3 s after Nav2 reports
the goal), and its `error_m` is measured after that (tested: two oven-to-island drives stopped 6.2
and 5.9 cm from the island pose; the same 3 s later). A sideways drive along the counters longer than
1.6 m goes in equal legs on the straight line, one Nav2 goal each: in one goal, Nav2 made no progress
for 80 to 120 s from the oven to the fridge and over 3 minutes from the cupboard to the fridge; in two
legs the oven to the fridge took 15 s.

### Knowledge and questions

The skills server keeps what the robot knows (`kitchen_knowledge.py`): the static facts of
`scene.yaml` (meals, storage places, table layout, names, dates) and the run state: per object
`unknown` (not checked yet), `present`, `missing` or `expired` (set by `inspect` and `take_out`), the
battery and the held object and what is on the island. After every change it publishes a JSON
snapshot on `/kitchen/knowledge` (transient local: a new subscriber gets the newest one at once).

The robot asks the people through `kitchen_interaction.py`, which serves `/kitchen/ask`
(`kitchen_interfaces/srv/Ask`: `question_id`, `text`, `options`, `timeout_s` → `answer`, empty if
none, and `answered`). The question ids are in `scene.yaml` (`questions`); what each one asks and
what follows from the answer is in [The questions](#the-questions). The behaviour tree may give a
question fewer options than `scene.yaml` (Q1: `options="0..${people}"`).

```bash
# Terminal 3: answer the robot's questions by typing (terminal mode) ...
ros2 run kitchen_gazebo kitchen_interaction.py
# ... or from a file: question id -> answer, or "silence" (script mode)
ros2 run kitchen_gazebo kitchen_interaction.py --ros-args \
  -p answers_file:=$(ros2 pkg prefix kitchen_gazebo)/share/kitchen_gazebo/config/answers_example.yaml

ros2 service call /kitchen/ask kitchen_interfaces/srv/Ask \
  "{question_id: Q0, text: 'How many of you are eating?', options: ['1', '2', '3', '4'], timeout_s: 30.0}"
```

In terminal mode the answer must be one of the options (case does not matter, a unique beginning
such as `y` is enough); with no answer after `timeout_s` the question is unanswered. In script mode a
list answers the same question several times in order. Every question and answer is published on
`/kitchen/answers`, and every message on `/kitchen/robot_says` (JSON with a `text` field) is printed.

### Breakfast for 1 to 4 people

`--scenario breakfast` (tree `Breakfast` in `kitchen_tasks.xml`; `--scenario set_for_two`, the former
name, runs it too). The robot asks how many people are eating and what they would like, plans the
table with the task planner and carries the plan out action by action. Rules in brackets (see
[Explanation events](#explanation-events)).

#### The questions

| Id | Question (examples) | Asked when | Answers | What follows |
|----|---------------------|------------|---------|--------------|
| Q0 | "How many of you are eating?" | after the drive in | `1` to `4` | the table is planned for that many people |
| Q1 | "How many of you would like cereal with milk?" | after Q0 | `0` up to Q0's answer | the others have bread and cheese; the people sit at `seat_a`, `seat_b`, ... in order, those who want cereal first |
| Q2 | "Would the person who wanted cereal like bread and cheese instead?", "Shall the two of you who wanted cereal have bread and cheese instead?" | people cannot have the meal they wanted, and the other meal can be made for them (R2) | `yes`, `no` | `yes`: they have the other meal (R3); `no`: they get nothing, and the run ends if nobody else is having breakfast (R4); no answer: asked once more, then the run ends (R5) |
| Q3 | "Shall I carry on without the cereal?" | an item is gone from its storage place (R7a) or fell out of the hand (R7b) | `yes`, `no` | `yes`: the rest is planned again without it; `no`: the run ends |
| Q4 | "Shall I set the rest without the cheese, or stop?" | a taken-out item has expired; it is on the counter's `set_aside` spot (D1) | `set`, `stop` | `set`: the rest is planned again without it; `stop`: the run ends |
| Q5 | "Could you set it yourselves today, or shall I charge first?" | the battery is below what the whole run needs (D2) | `yourselves`, `charge` | `yourselves`: the run ends; `charge`: the robot charges first |

A question nobody answers ends the run; only Q2 is asked a second time first. The tree says nothing to
the people besides its questions, and a question holds only the question and its options: why it is
asked is an explanation event, which comes before it.

#### The task planner

`kitchen_planner.py` plans the table (pure Python, no ROS). The skills server calls it in the skill
`make_plan`, and `test/test_planner.py` tests it without the simulation.

- **Who sits where, what goes where (rules):** the people sit at `seat_a`, `seat_b`, ... in order,
  those who want cereal first. `problems`: a meal of which a main item is missing (`meal_missing`)
  or of which there are not enough bowls or plates for everyone (`not_enough`), with the people
  affected and whether the other meal can be made for them. `left_out`: missing optional items and
  those that depend on them (R1: no glasses without the orange juice; glasses only for the people
  having bread and cheese). Each item gets its island spot (`table_layout`): a bowl or plate on the
  seat's `main` spot, a glass on its `side` spot, the shared items on `middle[0..4]`.
- **In which order (PDDL):** the domain is `config/breakfast.pddl`, with the actions drive, inspect,
  take-out and set-down; driving costs the distance between the standing poses in cm, the other
  actions nothing. Each call writes two problems of that domain and solves them: the inspection tour
  (every storage place the table needs that was not inspected yet) and the serving plan (every item
  on its spot, from the current state: where the robot stands, what it holds, what is already on the
  island, which places it has inspected). Fast Downward solves both (A* with the blind heuristic: the
  cheapest plan, that is the shortest drive), Pyperplan if it fails.
- **Perishables last:** the milk, the cheese and the orange juice (the items with a best-before date)
  are taken out of the fridge only once every other item is on the island, so they are out of the
  cold as briefly as possible. This costs driving: the robot goes to the fridge at the end instead
  of on the way. The plan of the table is therefore also planned without the condition
  (`compare_without: ["perishables_last"]`), and the PLAN event gives both costs. In the acceptance
  tests the condition costs at most 2.2 m of driving: cereal for two (AT1) 16.36 m instead of 14.54 m;
  bread and cheese for two without orange juice (AT2) 17.55 m instead of 15.36 m; bread and cheese for
  two with orange juice (AT3) nothing, 28.35 m either way; four people, two of them with cereal (AT12)
  46.98 m instead of 45.16 m.
- **Replanning:** when an item is lost during the run (gone, dropped or expired) and the people want
  the robot to go on, `make_plan` with `items` (the plan in force) and `drop` plans the rest from
  where the robot stands: each item keeps its spot, the items already on the island stay, and the
  items that depend on the lost one are dropped too (once the orange juice is lost, its glasses are
  no longer brought; a glass already on the island stays there).
- **Battery:** `battery_needed` is what the plan uses (driving and handling at the `battery` rates of
  `scene.yaml`) plus 20 %.
- **Files:** every call saves the domain, problem and plan files into `~/kitchen_bt_runs/plans_<time>/`
  (one folder per start of the skills server, or `log_dir`): `make_plan_<n>_inspection_*`,
  `make_plan_<n>_serving_*` and, with `compare_without`,
  `make_plan_<n>_serving_without_perishables_last_*`, each as `_domain.pddl`, `_problem.pddl` and
  `_plan.txt` (the actions as Fast Downward writes them, then cost, engine, solving time and the
  battery needed).

The planner needs the Unified Planning library with Fast Downward and Pyperplan, installed into the
project folder once, in the versions pinned in `requirements-planner.txt` (pip itself comes from the
Ubuntu package `python3-pip`):

```bash
sudo apt install python3-pip
python3 -m pip install --target .pydeps -r requirements-planner.txt
```

| Skill | Parameters | What it does |
|-------|------------|--------------|
| `make_plan` | `people` (1-4), `cereal` (how many want cereal), `switches` / `declined` (meals whose problem the people accepted / declined the other meal for), `assume_present` (plan as if every object were there: the battery a whole run needs), `purpose` (returned as it is: battery, inspection, plan, check, replan), `without`, `compare_without` (conditions to plan the serving without as well, to compare), `log_dir`; to replan instead: `items` (the plan in force, object -> spot) and `drop` (the objects to go on without) | plans from what the robot knows now (inventory, held object, island, inspected places, where it stands); returns `seats`, `problems` (with `short_name`, `other_possible`, `other_why`, `other_places`: what the other meal needs that has not been checked yet), `left_out`, `items`, the ordered `actions` (inspection tour, then serving; each with its `pddl`, a drive with the item it `carrying`, and a `label`), `inspection` and `serving` (`actions`: how many), `cost`, `engine`, `solve_time_s`, `conditions`, `battery_needed`, `files`, and with `compare_without` `compared` (`without`, `cost`, the serving plan's `actions`); a replan keeps each item's spot and returns `dropped` (the lost objects, then those that depend on them) and `dependents` |

```bash
python3 src/kitchen_gazebo/scripts/kitchen_planner.py 4 --cereal 2               # print a plan, and its cost without perishables last
python3 src/kitchen_gazebo/scripts/kitchen_planner.py 3 --cereal 3 --variant V9 --switch breakfast_1
python3 src/kitchen_gazebo/scripts/kitchen_planner.py 3 --cereal 3 --variant V9 --decline breakfast_1
cd src/kitchen_gazebo && python3 -m pytest test/test_planner.py                  # tests, no simulation
ros2 service call /kitchen_skills/execute kitchen_interfaces/srv/Skill \
  "{skill: make_plan, params_json: '{\"people\": 4, \"cereal\": 2}'}"
```

Fast Downward is started without its driver script (the same translator, loaded from one zip of its
modules, then the search): on a Windows drive under WSL the driver alone takes 1-2 s per call.

#### The run

1. Drive in to the counter; ask how many are eating (Q0) and how many of them would like cereal with
   milk (Q1).
2. Battery (D2): `make_plan` as if every object were there gives the battery the whole run needs
   (`battery_needed`, with 20 % margin). Below it the robot asks Q5: `yourselves` ends the run,
   `charge` charges first (the inspection is then planned again, from the charger).
3. Inspect the storage places the table needs, in the order of that plan's inspection tour, then plan
   the table (`make_plan`) from what the robot knows. An item's best-before date is only checked when
   it is taken out (D1), so until then an item that is there counts as available.
4. For each problem (people who cannot have the meal they wanted: a main item is missing, or there
   are too few bowls or plates for all of them): if the other meal can be made for them, the robot
   first inspects the places that meal needs and that were not inspected yet, plans again, and then
   offers it with Q2 (R2). `yes`: they have it (R3, the table is planned with the switch); `no`: they
   get nothing and the robot sets the table for the others, or ends the run if nobody is left (R4);
   no answer, asked twice: the run ends (R5). If the other meal cannot be made for them either, they
   get nothing (R6), and the run ends if nobody is left.
5. A missing optional item is left out, with the items that depend on it (R1: no glasses without the
   orange juice).
6. The plan is published as a step of its own (`"skill": "plan"`, the plan in `params`; the PLAN
   event) before its first action, and then carried out by one generic node, `PlanAction`: drive ->
   `navigate`, take-out -> `take_out`, set-down -> `place` (at the item's spot), inspect -> `inspect`.
7. An expired item is put on the counter spot `set_aside` and the robot asks Q4 (D1). An item that is
   gone (`take_out` fails with `item_gone`, R7a) or falls out of the hand (`navigate` fails with
   `dropped`, R7b) leads to Q3. After `set` or `yes` the robot updates what it knows and replans the
   rest from where it stands, without the lost item and the items that depend on it (`make_plan` with
   `items` and `drop`); the new plan is published as a step (`"skill": "replan"`, with the reason; the
   REPLAN event) and carried out.

The run summary lists, besides what the robot did, what went wrong and the questions: who eats what
(each seat's meal, and why if it is not the one wanted), the plan and every replan with their actions,
and what was set at each seat and in the middle. A run ended by a rule says which one, e.g.
`Result: ENDED (rule R4) after 106 s: the people said no to bread and cheese for the two people who wanted cereal, and nobody else is having breakfast`.

#### Scene variants

The scene variants (launch argument `variant:=`, `config/scene.yaml` `variants`) set up the
situations of these rules; the acceptance tests use them:

| Variant | Scene |
|---------|-------|
| V0 | everything there |
| V1 | no orange juice |
| V2 | no milk |
| V3 | no milk (for the test in which nobody answers) |
| V4 | no milk and no bread |
| V5 | no milk, and the cheese has expired |
| V6 | the battery starts at 20 %, below what any breakfast run needs |
| V7 | the cereal is there at the inspection, but is removed from Gazebo once the robot moves on |
| V8 | the milk slips out of the hand halfway through the drive that carries it to the island |
| V9 | only two bowls (bowl_3 and bowl_4 are not there): not enough bowls for everyone at a table for three or four |

In V8 the milk lands beside the robot on the hand's side, at the free floor spot nearest below the
hand that stays at least 8 cm off every route the base drives (on the way to the island the robot
drives towards its left hand, so straight down would be in its path; the laser, 30 cm up, cannot see
it). The `dropped` result gives its position and `route_clearance_m`.

### Explanation events

`kitchen_monitor.py` (started by `kitchen_tasks.launch.py` unless `explain:=false`) watches the run
and raises the explanation events, so all explanations come from one place. It reads what the tree
expects (before every action the runner publishes the step on `/kitchen_bt/step`, JSON: `step`,
`path`, `skill`, `params`, `expected`), what happened (`/kitchen_skills/events`, including the
`variant` events of V7 and V8), what the robot knows (`/kitchen/knowledge`) and the questions and
answers (`/kitchen/answers`), and publishes each event on `/kitchen/events` (JSON):

```json
{"event_id": "E1", "time": 152.3, "level": "explanation", "rule": "R2", "taxonomy_leaf": "context-aware: suggestion",
 "facts": {"meal": "breakfast_1", "other_meal": "breakfast_2", "people": ["seat_c"], "kind": "not_enough",
           "missing": ["bowl_3", "bowl_4"], "why": {"bowl_3": "missing", "bowl_4": "missing"},
           "short": {"bowl": {"have": 2, "need": 3}}, "affected": 1, "seats": ["seat_c"], "set_items": []}}
```

`time` is simulation time; `level` is `explanation` for the rules and `status` for PLAN and REPLAN;
`facts` holds what a sentence about the event needs (object and meal ids from `scene.yaml`, the seats
of the people concerned, dates, levels, answers, and `set_items`: what is already on the island). R2,
R4 and R6 also name the problem: its `kind` (`meal_missing` or `not_enough`), how many people it
affects (`affected`) and their `seats`. Each rule is raised once per run for the same meal or object;
R1, R2 and R6 come from the plan of the table (`make_plan` with purpose `plan`):

| Rule | When | Taxonomy leaf |
|------|------|---------------|
| R1 | a meal is served, an optional item is missing (it is left out) | context-aware: autonomous action |
| R2 | people cannot have the meal they wanted, the other meal can be made for them and what it needs has been checked (offered with Q2) | context-aware: suggestion |
| R3 / R4 / R5 | Q2 answered `yes` / `no` / not at all (asked twice) | confirmation |
| R6 | people cannot have the meal they wanted, and the other meal cannot be made for them either | disobedience: contextual condition |
| R7a | an item is gone from its storage place after the check (`take_out`: `item_gone`) | failure: user fault |
| R7b | the carried item fell out of the hand (`navigate`: `dropped`) | failure: system error |
| D1 | a taken-out item has expired and is not served | disobedience: contextual condition |
| D2 | the battery is below what the whole run needs (`make_plan` as if every object were there) | disobedience: system condition |
| PLAN | the plan the robot carries out is published (the tree's step `plan`, once per run) | none (level `status`) |
| REPLAN | the rest of the plan is made again after an item is lost (step `replan`) | none (level `status`) |

PLAN gives the plan so that a later explanation can answer questions about it: `people`, `cereal`,
`seats` (the meal per seat, `null` for a seat that gets nothing), `switched`, `inspection` (the places
in the order the planner's tours visited them), `serving` (the serving actions in order, in PDDL),
`items` (each item's spot), `cost` (cm driven), `engine`, `solve_time_s`, `conditions`
(`perishables_last`), `perishables`, `left_out`, `cost_without_perishables_last` (the same plan
planned without that condition) and `perishables_last_costs` (the difference, in cm). REPLAN gives its
`reason` (R7a, R7b or D1), `why` (the tree's words, e.g. `item_gone: breakfast_cereal`), `lost`,
`dependents` (items dropped because they need a lost one, e.g. the glasses without the orange juice),
`dropped` (both) and the new plan (`serving`, `items`, `cost`, `engine`, `solve_time_s`, `conditions`).

An event comes before the question that follows it (R2 before Q2, D2 before Q5, R7a/R7b before Q3,
D1 before Q4): before each question and at the end of the run the runner calls
`/kitchen_monitor/sync` (`std_srvs/Trigger`; the answer lists the ids of the events raised since the
last call) and waits until those events have arrived. Every event goes into the run's `.jsonl`
(`"event": "explanation"`). Until the wording exists, each event is also said as a placeholder on
`/kitchen/robot_says` (`{"level", "event_id", "rule", "text": "<rule>: <facts>"}`), which
`kitchen_interaction.py` prints. With `explain:=false` the run is the same, and the people only see
the bare questions.

### Acceptance tests

`run_acceptance.sh` runs the acceptance tests of breakfast, each in a fresh headless simulation
(`gui:=false`) with its variant and answers file, and checks the run's `.jsonl`
(`breakfast_<time>.jsonl`) with `acceptance_check.py` (which also holds the tests). A test takes 2 to
11 minutes (AT11 twice AT3), all fourteen about 100 minutes. Before the behaviour tree starts, the
script waits for the skills and for Nav2 to be active (usually 17 to 18 s after the start). If Nav2 is
not active after 120 s (`NAV2_TIMEOUT`; seen once: a lifecycle transition of Nav2 went unanswered and
its lifecycle manager waited for it for ever), the test's simulation is stopped and started once
more; the first start's log stays as `launch_start_1.log`.

```bash
ros2 run kitchen_gazebo run_acceptance.sh                  # all fourteen
ros2 run kitchen_gazebo run_acceptance.sh AT1 AT2 AT4      # some of them
ros2 run kitchen_gazebo run_acceptance.sh --out ~/kitchen_bt_runs/acceptance_<time> AT7   # again, in that folder
# check saved runs again, without the simulation (e.g. after changing a check)
ros2 run kitchen_gazebo acceptance_check.py check AT11 ~/kitchen_bt_runs/acceptance_<time>/AT11
ros2 run kitchen_gazebo acceptance_check.py report ~/kitchen_bt_runs/acceptance_<time>
```

| Test | Variant | Answers | Expected | Last result |
|------|---------|---------|----------|-------------|
| AT1 | V0 | Q0=2, Q1=2 | PLAN only; island: two bowls, milk, cereal | pass, 288 s |
| AT2 | V1 | Q0=2, Q1=0 | R1, PLAN; island: bread, cheese, two plates (no juice, no glasses) | pass, 294 s |
| AT3 | V2 | Q0=2, Q1=2, Q2=yes | R2, R3, PLAN; island: bread, cheese, two plates, orange juice, two glasses | pass, 455 s |
| AT4 | V2 | Q0=2, Q1=2, Q2=no | R2, R4; island empty | pass, 120 s |
| AT5 | V3 | Q0=2, Q1=2, Q2 silence | R2, R5; island empty; Q2 asked twice | pass, 178 s |
| AT6 | V4 | Q0=2, Q1=2 | R6; island empty; Q2 never asked | pass, 118 s |
| AT7 | V5 | Q0=2, Q1=2, Q2=yes, Q4=set | R2, R3, PLAN, D1, REPLAN; the cheese on the counter's `set_aside` spot; island: the other 6 items | pass, 449 s |
| AT8 | V6 | Q0=2, Q1=0, Q5=charge | D2, then the charge, then PLAN and the 7 items of bread and cheese for two | pass, 469 s |
| AT9 | V7 | Q0=2, Q1=2, Q3=yes | PLAN, R7a, REPLAN (without the cereal); island: two bowls, milk | pass, 253 s |
| AT10 | V8 | Q0=2, Q1=2, Q3=yes | PLAN, R7b, REPLAN (without the milk); island: two bowls, cereal; the milk stays where it fell | pass, 279 s |
| AT11 | V2 | Q0=2, Q1=2, Q2=yes | repeatability: AT3 run twice; both pass AT3, and the steps, the events (rule, leaf, facts) and the questions with their answers are the same in both runs, in the same order (times, positions, solving times and plan file paths left out) | pass, 459 s / 459 s |
| AT12 | V0 | Q0=4, Q1=2 | PLAN; island: all 11 items; the perishables taken out last; the storage places inspected in the planner's order | pass, 652 s |
| AT13 | V9 | Q0=3, Q1=3, Q2=yes | R2 (`not_enough`, 1 person, `seat_c`), R3, PLAN; island: two bowls, milk, cereal, bread, cheese, orange juice, one plate, one glass | pass, 536 s |
| AT14 | V9 | Q0=3, Q1=3, Q2=no | R2, R4, PLAN; island: two bowls, milk, cereal (the third person gets nothing) | pass, 294 s |

Every test also checks how the run ends (SUCCESS, or the rule it ends by), the questions asked, that
every event has its rule and its taxonomy leaf (PLAN and REPLAN: level `status`, no leaf) and comes
before the question that follows it, and that the log has no gap longer than 60 s without a step,
skill answer or event. A PLAN or REPLAN event must hold the whole plan (the facts listed in
[Explanation events](#explanation-events)); R2, R4 and R6 must name the problem's kind, the number of
people and their seats where the test gives them (AT3, AT4, AT6: `meal_missing`, 2 people, `seat_a`
and `seat_b`; AT13, AT14: `not_enough`, 1 person, `seat_c`); a REPLAN its reason and what was
dropped. AT12 also checks that no perishable is taken out before the last other item is on the
island, and that the robot inspected the storage places in the order of the planner's tours, the
order the PLAN event gives. What is on the island is read from the objects' poses after the run
(skill `object_pose`) and from the log. AT11 compares each step by its path in the tree, skill,
parameters and expected result, and writes the two runs side by side to `AT11/comparison.txt`,
marking every difference. The last results are from 2026-12-15 (time from the start of the behaviour
tree to its end; AT4 from a second run, after Nav2 had not come up in the first).

At the end the script prints two tables: each test's result, events, items on the island and run
time; and values that are watched but not checked (for AT11 one row per run): the largest stop
distance from the island standing pose (target: under 8 cm), the `set_aside` placement (distance from
the robot, error), the lowest battery level, skills that needed a retry, Nav2 resets (from the launch
log), timestamps that go backwards, in AT10 the milk's pose right after the drop and at the end, the
solving time of every plan (`make_plan` by its purpose: battery, inspection, check, plan, replan; 0.00
when there was nothing to solve, e.g. while a meal problem is still open and the table has no items)
and the run time.
A skill that repeated a step inside (a Nav2 goal sent again after it was refused, a simulator call
repeated after a timeout) lists it in its result's `retries`.

### Output

| Where | What |
|-------|------|
| `~/kitchen_bt_runs/<scenario>_<time>.jsonl` | every behaviour-tree status change and skill answer, and the explanation and status events |
| `~/kitchen_bt_runs/<scenario>_<time>_explanation.txt` | the run summary: what the robot did, what went wrong and why, the questions, result; for breakfast also who eats what, the plan and every replan, and what was set |
| `~/kitchen_bt_runs/plans_<time>/` | the domain, problem and plan files of every `make_plan` call (one folder per start of the skills server): inspection, serving and, for the comparison, serving without perishables last |
| `~/kitchen_bt_runs/<scenario>_<time>.btlog` | behaviour-tree log that Groot2 can replay |
| `~/kitchen_bt_runs/<scenario>_<time>_interaction.log` | what kitchen_interaction.py printed (with `--answers`) |
| `~/kitchen_bt_runs/acceptance_<time>/` | acceptance tests: per test its launch log (and `launch_start_1.log` if the simulation was started twice), run logs, final object poses and `result.json` (AT11: `run_1/`, `run_2/` and `comparison.txt`); the tables in `report.txt` |
| `/kitchen_skills/events` (ROS topic) | every skill answer, live |
| `/kitchen_bt/step` (ROS topic) | every action before it starts, with the result the tree expects (a plan action also with its `plan_action`, e.g. `(take-out milk fridge)`), and the plan and every replan (`"skill": "plan"` / `"replan"`) |
| `/kitchen/knowledge` (ROS topic) | what the robot knows, a JSON snapshot after every change |
| `/kitchen/answers` (ROS topic) | every question the robot asks and its answer |
| `/kitchen/events` (ROS topic) | the explanation events and the status events PLAN and REPLAN (`kitchen_monitor.py`) |
| `~/kitchen_tasks.log` | simulation log when started with `run_demo.sh` |

### Explanation dashboard

The dashboard (`src/kitchen_dashboard`, see its `README.md`) shows what the robot reported during a
run. It needs the Qt 5 packages from the install line above. Build it from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to kitchen_dashboard
source install/setup.bash
```

To see every event from the start of a run, use three terminals. Source ROS 2 and
`install/setup.bash` in each terminal:

```bash
# Terminal 1: simulation and skills server
ros2 launch kitchen_gazebo kitchen_tasks.launch.py
```

```bash
# Terminal 2: explanation dashboard
unset QT_IM_MODULE
QT_QPA_PLATFORMTHEME=qt5ct ros2 run kitchen_dashboard kitchen_dashboard
```

```bash
# Terminal 3: run the task
ros2 run kitchen_bt kitchen_bt_runner --scenario set   # or: clean
```

It shows recent skill results and their explanations from `/kitchen_skills/events`. Events
appear when a skill completes; the dashboard does not currently display live navigation
progress or control the robot.

To preview the interface without replacing the running dashboard, build to a separate
temporary colcon workspace and launch its binary:

```bash
# From the workspace root, after sourcing ROS 2 and install/setup.bash
colcon --log-base /tmp/xcps-dashboard-preview/log build \
  --packages-select kitchen_dashboard \
  --build-base /tmp/xcps-dashboard-preview/build \
  --install-base /tmp/xcps-dashboard-preview/install

QT_QPA_PLATFORM=xcb QT_QPA_PLATFORMTHEME=qt5ct \
  /tmp/xcps-dashboard-preview/install/kitchen_dashboard/lib/kitchen_dashboard/kitchen_dashboard \
  --preview-sample
```

The preview uses a separate window title, ROS node name, and preferences. Its example
records are local to the interface and are never published to ROS.

### Troubleshooting

- **The first start takes longer and the person is missing for a while:** Gazebo downloads the
  person model (about 26 MB) from Gazebo Fuel on the first start and keeps it in `~/.gz/fuel`. This
  needs internet once.
- **Gazebo exits with a `libpthread.so.0` / `GLIBC_PRIVATE` symbol error in the VS Code terminal:**
  VS Code's Snap GTK paths can leak into Gazebo's GUI process. Launch the simulation from Ubuntu
  Terminal instead; the dashboard can remain open from VS Code.

- **Nav2 resets itself under load:** its lifecycle managers count a node as dead when its bond
  heartbeat is late; the timeout is raised from 4 s to 20 s (`bond_timeout` in `nav2_params.yaml`,
  from `make_nav2_params.py`), after two resets were seen in WSL.

## Repository layout

| Package | Contents |
|---------|----------|
| `src/kitchen_gazebo` | Gazebo world, launch files, Nav2 configuration and map, objects, RViz configs, and the scripts: robot skills server (`kitchen_skills.py`) and what it knows (`kitchen_knowledge.py`), the task planner (`kitchen_planner.py`, PDDL domain `config/breakfast.pddl`, tests in `test/`), the people's side of questions (`kitchen_interaction.py`), the explanation events (`kitchen_monitor.py`), the acceptance tests (`run_acceptance.sh`, `acceptance_check.py`), PR2 kinematics for aiming the head (`pr2_ik.py`), generators for the Gazebo models, map and Nav2 parameters |
| `src/kitchen_bt` | behaviour tree for setting the table, clearing it and setting the breakfast table with the task planner (`behavior_trees/kitchen_tasks.xml`) and its runner, which writes the explanation log |
| `src/kitchen_interfaces` | `Skill.srv`: one robot skill call (skill name + JSON parameters → success, reason, JSON result); `Ask.srv`: one question to the people (id, text, options, timeout → answer, answered) |
| `src/kitchen_dashboard` | a read-only desktop dashboard (Qt Quick) that shows the skill results and the explanation events of a run; details in its own `README.md` |
| `src/pr2_description` | the lab's PR2 model (from PyCRAM); meshes from `PR2/pr2_common` (BSD) |
| `src/iai_kitchen` | the lab's IAI kitchen model (from PyCRAM); meshes from `code-iai/iai_maps` |
| `docs/` | recordings and pictures of the original lab and the simulation |

Generated files are already in the repository. After changing a generator script, run it again and
rebuild, e.g. `python3 src/kitchen_gazebo/scripts/make_gazebo_urdfs.py && colcon build`.

## Notes

- **Robot:** The simulation uses the lab's PR2. If the robot is changed, the kitchen, objects, behaviour tree, and explanation layer stay;
  the robot model, the head aiming, and the Nav2 footprint change.
- **Differences to the original lab:** The robot starts outside the kitchen instead of at (1, 2),
  where its base would be inside the oven; the objects start put away (fridge, drawers) instead of
  on the counter; the entrance is 1.93 m wide instead of 1.49 m (the PR2 with
  parked arms does not fit through the lab's); the objects stand next to the sink instead of above
  its basin; chairs, a stack of boxes and a person are added; with chairs at the island's long sides,
  the robot sets the table from the island's south end, and the goals there are spread so the
  objects do not touch. Instead of grasping, objects move into the robot's hand (see Carrying).
  All positions are in `src/kitchen_gazebo/config/scene.yaml`.
- **Models added for the scene:** the chair and the boxes were made for this project; the person is
  OpenRobotics' "Standing person" from Gazebo Fuel (CC0 1.0).
