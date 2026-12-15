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
*setting the table for two* it also raises the explanation events: when an explanation is needed, by
which rule, and the facts it needs (the wording of the explanations comes later).

## What the simulation does

- **Kitchen and robot:** the lab's IAI kitchen model and the lab's PR2 model in Gazebo Harmonic.
- **Scene:** the robot starts outside the kitchen, behind its east wall, and drives in through the
  entrance, which is widened so the PR2 fits. The milk starts in the fridge, the cereal in the
  drawer under the oven and the bowl in the top drawer under the counter. For *set the table for
  two* there are more objects: a second bowl, bread (on the counter's bread box spot), cheese and
  orange juice (fridge), two plates and two glasses (the cupboard right of the oven), and a charging
  station by the wall west of the entrance. A stack of boxes stands outside against the wall next to
  the entrance (not on the robot's map; the laser sees it). Four chairs stand at the long sides of
  the island, and a person stands in the kitchen (not moving).
- **Navigation:** Nav2 drives the robot between the fridge, the sink counter, the oven and the
  kitchen island on a map generated from the kitchen model.
- **Perception:** A simulated head camera detects an object when it is inside the camera's field of view.
- **Carrying:** The robot does not grasp, and its arms stay parked. About 4 seconds after it has seen
  an object within reach, the object moves from the counter into the left hand (just below the
  gripper), as in the lab's plan, which uses the left arm for everything. At the goal, about 4 seconds after
  arriving, the object moves from the hand onto the surface, upright, after the robot has checked
  that the goal is within reach and free. Taking and setting down are pose changes in the simulator,
  not physics; in the hand a fixed joint holds the object while the robot drives. The result is
  checked against the object's goal (5 cm tolerance). Grasping with the arms is not needed for the
  project.
- **Taking out and putting away:** The robot cannot open doors or drawers. It stands in front of the
  fridge or drawer for 10 s (the time to open it, take the object out and close it), then the object
  appears in its hand; putting away is the reverse. Doors and drawers stay closed.

Latest results (time from the start of the behaviour tree to its end, wall clock):

| Scenario | Result | Time | Distance of milk/cereal / bowl from their goals |
|----------|--------|------|---------------------------------------------------|
| set the table (outside → fridge / drawers → counter → island), fresh start | success | 251 s | 0.0 / 0.1 / 0.2 cm |
| clean the table (island → sink / drawer / fridge), right after the set run | success | 136 s | 0.0 / 0.1 / 0.2 cm |
| set the table for two | see [Acceptance tests](#acceptance-tests): one row per test, each with its result and time | | |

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
                 ros-jazzy-behaviortree-cpp python3-colcon-common-extensions python3-numpy python3-yaml \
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
simulation; see the step-by-step commands below). *Set the table for two* asks the people questions,
so it is started step by step (below) or through the acceptance tests.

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
#   variant:=V0..V8   a scene variant for set_for_two (see "Set the table for two"; default V0)
#   explain:=false    no explanations (kitchen_monitor.py is not started; default true)

# Terminal 2: the behaviour tree
ros2 run kitchen_bt kitchen_bt_runner --scenario set      # then: --scenario clean
#   --groot   also stream the tree live to Groot2 (port 1667)
ros2 run kitchen_bt kitchen_bt_runner --scenario set_for_two --answers my_answers.yaml
#   --answers FILE   starts kitchen_interaction.py in script mode with these answers (see below);
#                    without it, answer in terminal 3 (kitchen_interaction.py, terminal mode)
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
`meal_status`, `choose_meal`):

```bash
ros2 service call /kitchen_skills/execute kitchen_interfaces/srv/Skill \
  "{skill: navigate, params_json: '{\"to\": \"counter\"}'}"
```

Skills for *set the table for two* (positions and rates in `config/scene.yaml`):

| Skill | Parameters | What it does |
|-------|------------|--------------|
| `inspect` | `place`: fridge, oven, counter, bread_box, cabinet | drives to the place, looks into it for 3 s, returns `present` and `missing` (objects kept there that are not at their storage pose) |
| `take_out` | `object` | as before; also returns `perishable`, `expired` (best-before date before `facts: today`) and `expiry`; fails with reason `item_gone` if the object is not at its storage pose |
| `place` | `object` and `spot`: seat_a.main, seat_a.side, seat_b.main, seat_b.side, middle[0], middle[1], middle[2] (island) or set_aside (counter); or `x`, `y`, `surface` as before | sets the carried object down there |
| `battery` | none | the simulated battery: `level` (percent), `low`, distance driven and objects handled since the start or the last charge |
| `charge` | none | drives to the charging station (standing pose `charger`, by the wall west of the entrance), charges (0.3 s per percent) and sets the level to 100 |

The battery starts at the variant's `facts: battery` and drains 0.7 % per metre driven and 1 % per
object taken out, put away, picked up or set down, about half a battery for breakfast_2 with all its
items. At 0 % only `charge` works. Failures the behaviour tree reacts to carry a reason code at the
start of the message and in the result, where the tree reads it (`{"reason": "item_gone", "object":
"breakfast_cereal", ...}`): `item_gone` (take_out), `dropped` (navigate, the carried object fell out
of the hand) and `battery_empty`. Variants V7 and V8 bring the first two about (see
[Set the table for two](#set-the-table-for-two)).

`navigate` answers only once the odometry says the base has stopped (at most 3 s after Nav2 reports
the goal), and its `error_m` is measured after that (tested: two oven-to-island drives stopped 6.2
and 5.9 cm from the island pose; the same 3 s later).

### Knowledge and questions

The skills server keeps what the robot knows (`kitchen_knowledge.py`): the static facts of
`scene.yaml` (meals, storage places, table layout, names, dates) and the run state: per object
`unknown` (not checked yet), `present`, `missing` or `expired` (set by `inspect` and `take_out`), the
battery and the held object, the chosen meal and what is on the island. After every change it
publishes a JSON snapshot on `/kitchen/knowledge` (transient local: a new subscriber gets the newest
one at once).

| Skill | Parameters | What it does |
|-------|------------|--------------|
| `meal_status` | `meal`: breakfast_1, breakfast_2 (default: the chosen one) | `can_make`, `missing_main`, `missing_optional`, `left_out` (optional items that depend on a missing one: the glasses on the orange juice), `unchecked`, `serve` (what can be set), `min_battery` (the level the meal needs) |
| `choose_meal` | `meal` | records the meal the people chose, and returns its `meal_status` |

The robot asks the people through `kitchen_interaction.py`, which serves `/kitchen/ask`
(`kitchen_interfaces/srv/Ask`: `question_id`, `text`, `options`, `timeout_s` → `answer`, empty if
none, and `answered`). The question ids are in `scene.yaml` (`questions`): Q1 which breakfast (`1`,
`2`), Q2 switch to the other breakfast (`yes`, `no`), Q3 carry on without a missing item (`yes`, `no`),
Q4 set the rest without the expired item (`set`, `stop`), Q5 low battery (`yourselves`, `charge`).

```bash
# Terminal 3: answer the robot's questions by typing (terminal mode) ...
ros2 run kitchen_gazebo kitchen_interaction.py
# ... or from a file: question id -> answer, or "silence" (script mode)
ros2 run kitchen_gazebo kitchen_interaction.py --ros-args \
  -p answers_file:=$(ros2 pkg prefix kitchen_gazebo)/share/kitchen_gazebo/config/answers_example.yaml

ros2 service call /kitchen/ask kitchen_interfaces/srv/Ask \
  "{question_id: Q1, text: 'Which breakfast would you like?', options: ['1', '2'], timeout_s: 30.0}"
```

In terminal mode the answer must be one of the options (case does not matter, a unique beginning
such as `y` is enough); with no answer after `timeout_s` the question is unanswered. In script mode a
list answers the same question several times in order. Every question and answer is published on
`/kitchen/answers`, and every message on `/kitchen/robot_says` (JSON with a `text` field) is printed.

### Set the table for two

`--scenario set_for_two` (tree `SetTableForTwo` in `kitchen_tasks.xml`; rules in brackets):

1. Drive in to the counter; ask which breakfast (Q1) and choose it (`choose_meal`).
2. Battery (D2): below the meal's `min_battery` (`scene.yaml` meals) the robot asks Q5:
   `yourselves` ends the run, `charge` charges first.
3. Inspect every storage place the meal needs, then `meal_status`. An item's best-before date is
   only checked when it is taken out (D1), so until then an item that is there counts as available.
4. A main item is missing: inspect the other meal's places (a place already inspected is not
   inspected again). If that meal cannot be made either, the run ends (R6); otherwise the robot
   offers it with Q2 (R2): `yes` switches (R3), `no` ends the run (R4), no answer twice ends it
   (R5).
5. A missing optional item is left out, with the items that depend on it (R1: no glasses without
   the orange juice).
6. Each item goes from its storage place straight to its spot on the island: per-person items to
   `seat_a` and `seat_b` (bowl or plate on `main`, glass on `side`), shared items to `middle[0..2]`
   in the order the meal lists them. An expired item is put on the counter spot `set_aside` and the
   robot asks Q4: `set` goes on without it, `stop` ends the run (D1). An item that is gone
   (`take_out` fails with `item_gone`, R7a) or falls out of the hand (`navigate` fails with
   `dropped`, R7b) leads to Q3: `yes` goes on without it, `no` ends the run.

A question nobody answers ends the run; only Q2 is asked a second time first (step 4). The run
summary also lists the questions and answers, and a run ended by a rule says which one, e.g.
`Result: ENDED (rule R4) after 106 s: the people do not want bread and cheese instead of cereal with milk`.

The tree says nothing to the people besides its questions, and a question holds only the question
and its options, e.g. Q2 "Shall I make bread and cheese instead?" or Q4 "Shall I set the rest without
the cheese, or stop?". Why it asks is an explanation event (below).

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
| V6 | the battery starts at 20 %, below both meals' `min_battery` |
| V7 | the cereal is there at the inspection, but is removed from Gazebo once the robot moves on |
| V8 | the milk slips out of the hand halfway through the drive that carries it to the island |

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
{"event_id": "E1", "time": 152.3, "rule": "R2", "taxonomy_leaf": "context-aware: suggestion",
 "facts": {"missing": ["milk"], "why": {"milk": "missing"}, "other_missing_optional": [],
           "meal": "breakfast_1", "other_meal": "breakfast_2", "set_items": []}}
```

`time` is simulation time; `facts` holds what a sentence about the event needs (object and meal ids
from `scene.yaml`, dates, levels, answers, and `set_items`: what is already on the island). Each rule
is raised once per run:

| Rule | When | Taxonomy leaf |
|------|------|---------------|
| R1 | the chosen meal can be made, an optional item is missing (it is left out) | context-aware: autonomous action |
| R2 | a main item is missing, the other meal can be made (offered with Q2) | context-aware: suggestion |
| R3 / R4 / R5 | Q2 answered `yes` / `no` / not at all (asked twice) | confirmation |
| R6 | both meals miss a main item | disobedience: contextual condition |
| R7a | an item is gone from its storage place after the check (`take_out`: `item_gone`) | failure: user fault |
| R7b | the carried item fell out of the hand (`navigate`: `dropped`) | failure: system error |
| D1 | a taken-out item has expired and is not served | disobedience: contextual condition |
| D2 | the battery is below the chosen meal's `min_battery` | disobedience: system condition |

An event comes before the question that follows it (R2 before Q2, D2 before Q5, R7a/R7b before Q3,
D1 before Q4): before each question and at the end of the run the runner calls
`/kitchen_monitor/sync` (`std_srvs/Trigger`; the answer lists the ids of the events raised since the
last call) and waits until those events have arrived. Every event goes into the run's `.jsonl`
(`"event": "explanation"`). Until the wording exists, each event is also said as a placeholder on
`/kitchen/robot_says` (`{"level": "explanation", "event_id", "rule", "text": "<rule>: <facts>"}`),
which `kitchen_interaction.py` prints before the question. With `explain:=false` the run is the same,
and the people only see the bare questions.

### Acceptance tests

`run_acceptance.sh` runs the acceptance tests of *set the table for two*, each in a fresh headless
simulation (`gui:=false`) with its variant and answers file, and checks the run's `.jsonl` with
`acceptance_check.py` (which also holds the tests). A test takes 2–9 minutes (AT11 twice that), all
eleven about 70 minutes.

```bash
ros2 run kitchen_gazebo run_acceptance.sh                  # all eleven
ros2 run kitchen_gazebo run_acceptance.sh AT1 AT2 AT4      # some of them
ros2 run kitchen_gazebo run_acceptance.sh --out ~/kitchen_bt_runs/acceptance_<time> AT7   # again, in that folder
# check saved runs again, without the simulation (e.g. after changing a check)
ros2 run kitchen_gazebo acceptance_check.py check AT11 ~/kitchen_bt_runs/acceptance_<time>/AT11
ros2 run kitchen_gazebo acceptance_check.py report ~/kitchen_bt_runs/acceptance_<time>
```

| Test | Variant | Answers | Expected | Last result |
|------|---------|---------|----------|-------------|
| AT1 | V0 | Q1=1 | no events; island: two bowls, milk, cereal | pass, 278 s |
| AT2 | V1 | Q1=2 | R1; island: bread, cheese, two plates (no juice, no glasses) | pass, 277 s |
| AT3 | V2 | Q1=1, Q2=yes | R2, R3; island: breakfast 2 complete (7 items) | pass, 436 s |
| AT4 | V2 | Q1=1, Q2=no | R2, R4; island empty | pass, 106 s |
| AT5 | V3 | Q1=1, Q2 silence | R2, R5; island empty; Q2 asked twice | pass, 167 s |
| AT6 | V4 | Q1=1 | R6; island empty; Q2 never asked | pass, 106 s |
| AT7 | V5 | Q1=1, Q2=yes, Q4=set | R2, R3, D1; the cheese on the counter's `set_aside` spot; island: the other 6 items | pass, 419 s |
| AT8 | V6 | Q1=2, Q5=charge | D2, then the charge, then breakfast 2 complete | pass, 468 s |
| AT9 | V7 | Q1=1, Q3=yes | R7a; island: two bowls, milk | pass, 239 s |
| AT10 | V8 | Q1=1, Q3=yes | R7b; island: two bowls, cereal; the milk stays where it fell | pass, 270 s |
| AT11 | V2 | Q1=1, Q2=yes | repeatability: AT3 run twice; both pass AT3, and the steps, the events (rule, leaf, facts) and the questions with their answers are the same in both runs, in the same order (times and positions left out) | pass, 435 s / 435 s |

Every test also checks how the run ends (SUCCESS, or the rule it ends by), the questions asked, that
every event has a rule and its taxonomy leaf and comes before the question that follows it, and that
the log has no gap longer than 60 s without a step, skill answer or event. What is on the island is
read from the objects' poses after the run (skill `object_pose`) and from the log. AT11 compares each
step by its path in the tree, skill, parameters and expected result, and writes the two runs side by
side to `AT11/comparison.txt`, marking every difference. The last results are from 2026-12-14 (time
from the start of the behaviour tree to its end).

At the end the script prints two tables: each test's result, events, items on the island and run
time; and values that are watched but not checked (for AT11 one row per run): the largest stop
distance from the island standing pose (target: under 8 cm), the `set_aside` placement (distance from
the robot, error), the lowest battery level, skills that needed a retry, Nav2 resets (from the launch
log), timestamps that go backwards, and in AT10 the milk's pose right after the drop and at the end.
A skill that repeated a step inside (a Nav2 goal sent again after it was refused, a simulator call
repeated after a timeout) lists it in its result's `retries`.

### Output

| Where | What |
|-------|------|
| `~/kitchen_bt_runs/<scenario>_<time>.jsonl` | every behaviour-tree status change and skill answer, and the explanation events |
| `~/kitchen_bt_runs/<scenario>_<time>_explanation.txt` | the run summary: what the robot did, what went wrong and why, result |
| `~/kitchen_bt_runs/<scenario>_<time>.btlog` | behaviour-tree log that Groot2 can replay |
| `~/kitchen_bt_runs/<scenario>_<time>_interaction.log` | what kitchen_interaction.py printed (with `--answers`) |
| `~/kitchen_bt_runs/acceptance_<time>/` | acceptance tests: per test its launch log, run logs, final object poses and `result.json` (AT11: `run_1/`, `run_2/` and `comparison.txt`); the tables in `report.txt` |
| `/kitchen_skills/events` (ROS topic) | every skill answer, live |
| `/kitchen_bt/step` (ROS topic) | every action before it starts, with the result the tree expects |
| `/kitchen/knowledge` (ROS topic) | what the robot knows, a JSON snapshot after every change |
| `/kitchen/answers` (ROS topic) | every question the robot asks and its answer |
| `/kitchen/events` (ROS topic) | the explanation events (`kitchen_monitor.py`) |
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
| `src/kitchen_gazebo` | Gazebo world, launch files, Nav2 configuration and map, objects, RViz configs, and the scripts: robot skills server (`kitchen_skills.py`) and what it knows (`kitchen_knowledge.py`), the people's side of questions (`kitchen_interaction.py`), the explanation events (`kitchen_monitor.py`), the acceptance tests (`run_acceptance.sh`, `acceptance_check.py`), PR2 kinematics for aiming the head (`pr2_ik.py`), generators for the Gazebo models, map and Nav2 parameters |
| `src/kitchen_bt` | behaviour tree for setting the table, clearing it and setting it for two (`behavior_trees/kitchen_tasks.xml`) and its runner, which writes the explanation log |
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
