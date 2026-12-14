#!/bin/bash
# Acceptance tests of "set the table for two" (AT1-AT11; what each runs and expects is in
# acceptance_check.py).
#
#   ros2 run kitchen_gazebo run_acceptance.sh                  # all eleven
#   ros2 run kitchen_gazebo run_acceptance.sh AT1 AT2 AT4      # some of them
#   ros2 run kitchen_gazebo run_acceptance.sh --out DIR AT3    # into an earlier folder (AT3 is run again there)
#
# Each test starts the simulation headless (kitchen_tasks.launch.py gui:=false rviz:=false, with the
# test's variant), waits for "kitchen skills ready", runs the behaviour tree (set_for_two) with the
# test's answers file, reads every object's pose from the skills server, stops the simulation and
# checks the run's .jsonl (acceptance_check.py check). AT11 (repeatability) runs AT3 twice this way
# and then compares the two runs (acceptance_check.py check AT11). At the end it prints two tables:
# each test's result, events, items on the island and run time; and the watched values (stop
# distances, battery, retries, Nav2 resets, timestamps).
# Everything goes to ~/kitchen_bt_runs/acceptance_<time>/<test>/: answers.yaml, launch.log, the
# runner's output and logs (set_for_two_<time>.jsonl, ...), poses.json and result.json (AT11: one such
# folder per run, run_1 and run_2, and comparison.txt); the tables to
# ~/kitchen_bt_runs/acceptance_<time>/report.txt.
# Needs the workspace built and sourced (source install/setup.bash), and no simulation running.

READY_TIMEOUT=300    # s until "kitchen skills ready"
RUN_TIMEOUT=1200     # s for one run of the behaviour tree
# What the tests start; none of it may run before, and none of it is left running after a test.
PROCESSES='gz sim|kitchen_skills.py|kitchen_monitor.py|kitchen_interaction.py|kitchen_bt_runner|ros2 launch kitchen_gazebo|controller_server|planner_server|bt_navigator|lifecycle_manager|parameter_bridge'

CHECK="$(dirname "$(readlink -f "$0")")/acceptance_check.py"
RUNNER="$(ros2 pkg prefix kitchen_bt 2>/dev/null)/lib/kitchen_bt/kitchen_bt_runner"
if [ ! -x "$RUNNER" ] || [ ! -f "$CHECK" ]; then
  echo "kitchen_bt_runner or acceptance_check.py not found: build the workspace and source install/setup.bash"
  exit 1
fi

OUT="$HOME/kitchen_bt_runs/acceptance_$(date +%Y%m%d_%H%M%S)"
TESTS=()
while [ $# -gt 0 ]; do
  case "$1" in
    --out) OUT="$2"; shift 2 ;;
    AT*) TESTS+=("$1"); shift ;;
    *) echo "usage: run_acceptance.sh [--out DIR] [AT1 ... AT11]"; exit 2 ;;
  esac
done
[ ${#TESTS[@]} -eq 0 ] && read -r -a TESTS <<< "$(python3 "$CHECK" list)"

if pgrep -f "$PROCESSES" > /dev/null; then
  echo "A simulation or behaviour tree is already running; stop it first:"
  pgrep -af "$PROCESSES" | cut -c1-120
  exit 1
fi
mkdir -p "$OUT"

# Stops the simulation started in its own process group (setsid), and whatever is left of it.
stop_simulation() {
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 30); do
    kill -0 -- "-$1" 2>/dev/null || break
    sleep 1
  done
  kill -KILL -- "-$1" 2>/dev/null
  wait "$1" 2>/dev/null   # without bash's "Killed" notice
  for _ in $(seq 10); do
    pgrep -f "$PROCESSES" > /dev/null || return 0
    pkill -KILL -f "$PROCESSES"
    sleep 1
  done
  echo "  still running after the test:"
  pgrep -af "$PROCESSES" | cut -c1-120
}

# run_test TEST [DIR]: one run of TEST in DIR (default: $OUT/TEST).
run_test() {
  local test=$1 dir=${2:-$OUT/$1} variant answers launch t0
  rm -rf "$dir"
  mkdir -p "$dir"
  read -r variant answers < <(python3 "$CHECK" plan "$test" "$dir")
  if [ -z "$variant" ]; then
    echo "=== $test: unknown test"
    return
  fi
  echo "=== $test${2:+ (${dir#"$OUT"/})}: variant $variant, answers: $(tr '\n' ' ' < "$answers")($(date +%H:%M:%S))"
  t0=$(date +%s)
  setsid ros2 launch kitchen_gazebo kitchen_tasks.launch.py gui:=false rviz:=false variant:="$variant" \
    > "$dir/launch.log" 2>&1 &
  launch=$!
  until grep -q "kitchen skills ready" "$dir/launch.log"; do
    if [ $(( $(date +%s) - t0 )) -gt $READY_TIMEOUT ] || ! kill -0 "$launch" 2>/dev/null; then
      echo "  the robot skills were not ready after $(( $(date +%s) - t0 )) s (see $dir/launch.log)"
      break
    fi
    sleep 2
  done
  if grep -q "kitchen skills ready" "$dir/launch.log"; then
    echo "  skills ready after $(( $(date +%s) - t0 )) s; running the behaviour tree"
    t0=$(date +%s)
    timeout -s INT -k 30 $RUN_TIMEOUT "$RUNNER" --scenario set_for_two --answers "$answers" --log-dir "$dir" \
      > "$dir/runner.out" 2>&1
    echo "  runner exit code $? after $(( $(date +%s) - t0 )) s; $(grep -E '^Result' "$dir/runner.out")"
    wc -l < "$dir/launch.log" > "$dir/launch_lines"
    python3 "$CHECK" poses "$dir/poses.json" > "$dir/poses.out" 2>&1
  fi
  stop_simulation "$launch"
  python3 "$CHECK" check "$test" "$dir" | sed 's/^/  /'
}

for test in "${TESTS[@]}"; do
  read -r base times < <(python3 "$CHECK" repeat "$test")
  if [ -n "$base" ]; then
    # A repeat test (AT11): its base test several times (run_1, run_2, ...), then the runs compared.
    rm -rf "${OUT:?}/$test"
    for i in $(seq "$times"); do
      run_test "$base" "$OUT/$test/run_$i"
    done
    echo "=== $test: $base run $times times, the runs compared"
    python3 "$CHECK" check "$test" "$OUT/$test" | sed 's/^/  /'
  else
    run_test "$test"
  fi
done
echo
python3 "$CHECK" report "$OUT" | tee "$OUT/report.txt"
echo
echo "Results: $OUT (tables: $OUT/report.txt)"
