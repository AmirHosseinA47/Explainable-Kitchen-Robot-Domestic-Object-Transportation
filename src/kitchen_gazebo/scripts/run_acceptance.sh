#!/bin/bash
# Acceptance tests of "breakfast for 1 to 4 people" (AT1-AT14; what each runs and expects is in
# acceptance_check.py).
#
#   ros2 run kitchen_gazebo run_acceptance.sh                  # all fourteen
#   ros2 run kitchen_gazebo run_acceptance.sh AT1 AT2 AT4      # some of them
#   ros2 run kitchen_gazebo run_acceptance.sh --out DIR AT3    # into an earlier folder (AT3 is run again there)
#
# Each test starts the simulation headless (kitchen_tasks.launch.py gui:=false rviz:=false, with the
# test's variant), waits for "kitchen skills ready" and for Nav2 to be active (if Nav2 is not active
# after NAV2_TIMEOUT, the simulation is stopped and started once more; its first log is kept as
# launch_start_1.log), runs the behaviour tree (breakfast) with the
# test's answers file, reads every object's pose from the skills server, stops the simulation and
# checks the run's .jsonl (acceptance_check.py check). AT11 (repeatability) runs AT3 twice this way
# and then compares the two runs (acceptance_check.py check AT11). At the end it prints two tables:
# each test's result, events, items on the island and run time; and the watched values (stop
# distances, battery, retries, Nav2 resets, timestamps, the plans' solving times and the run time).
# Everything goes to ~/kitchen_bt_runs/acceptance_<time>/<test>/: answers.yaml, launch.log, the
# runner's output and logs (breakfast_<time>.jsonl, ...), poses.json and result.json (AT11: one such
# folder per run, run_1 and run_2, and comparison.txt); the tables to
# ~/kitchen_bt_runs/acceptance_<time>/report.txt.
# Needs the workspace built and sourced (source install/setup.bash), and no simulation running.
#
# Stopping: the script stops only the processes it started itself. A test starts two sessions of its
# own (setsid): the simulation (ros2 launch and everything it starts) and the behaviour tree (timeout,
# kitchen_bt_runner and its kitchen_interaction.py). At the end each gets SIGINT (its process group),
# then SIGKILL for whatever of it is left: the session's members and every descendant of its first
# process, each remembered with its start time so that a reused PID is never signalled. Nothing is
# ever stopped by name. Another simulation or behaviour tree (the names in PROCESSES, in a session
# that is not the test's) is left alone: if one runs before a test, the remaining tests are not run;
# if one appears during a test, the test is run to its end and a warning goes to the output and to
# <test>/other_processes.txt (it shares the ROS domain and the Gazebo world name, so it can disturb
# the run).
#
# READY_TIMEOUT, NAV2_TIMEOUT and RUN_TIMEOUT can be set in the environment (s).

READY_TIMEOUT=${READY_TIMEOUT:-300}    # s until "kitchen skills ready"
# s until Nav2 is active (its lifecycle manager says "Managed nodes are active"; usually after 17-18 s).
# Seen once: a lifecycle transition went unanswered ("failed to send response ... (timeout)") and the
# lifecycle manager waited for it for ever, so Nav2 never came up.
NAV2_TIMEOUT=${NAV2_TIMEOUT:-120}
STARTS=2                               # starts of the simulation per run, if Nav2 does not come up
NAV2_ACTIVE='lifecycle_manager_navigation.*Managed nodes are active'
RUN_TIMEOUT=${RUN_TIMEOUT:-1200}       # s for one run of the behaviour tree
# Names of simulation and behaviour-tree processes: only used to see whether another simulation runs.
PROCESSES='gz sim|kitchen_skills.py|kitchen_monitor.py|kitchen_interaction.py|kitchen_bt_runner|ros2 launch kitchen_gazebo|controller_server|planner_server|bt_navigator|lifecycle_manager|parameter_bridge'
OWN_SESSIONS=''   # the sessions the running test started (simulation, behaviour tree)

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
    *) echo "usage: run_acceptance.sh [--out DIR] [AT1 ... AT14]"; exit 2 ;;
  esac
done
[ ${#TESTS[@]} -eq 0 ] && read -r -a TESTS <<< "$(python3 "$CHECK" list)"

# Simulation or behaviour-tree processes this script did not start (not in a session of the running
# test): "pid command" per line.
others_running() {
  local pid line sid
  pgrep -af "$PROCESSES" | while read -r pid line; do
    sid=$(ps -o sid= -p "$pid" 2>/dev/null | tr -d ' ')
    [ -n "$sid" ] || continue
    [[ " $OWN_SESSIONS " == *" $sid "* ]] && continue
    echo "$pid ${line:0:110}"
  done
}

others=$(others_running)
if [ -n "$others" ]; then
  echo "A simulation or behaviour tree is already running (not started by this script; it is left alone)."
  echo "Stop it first:"
  echo "$others" | sed 's/^/  /'
  exit 1
fi
mkdir -p "$OUT"

# A process's start time (clock ticks after boot, field 22 of /proc/PID/stat); fails if it is gone.
started_at() {
  local stat
  stat=$(cat "/proc/$1/stat" 2>/dev/null) || return 1
  stat=${stat##*) }   # the fields after "pid (command) "; the command may hold spaces
  set -- $stat
  [ -n "${20}" ] && echo "${20}"
}

# The processes of session SID: its members and every descendant of its first process (in case one
# started a session of its own), as "pid:start".
own_processes() {
  local pid start
  for pid in $(ps -eo pid=,ppid=,sid= | awk -v s="$1" '
      { parent[$1] = $2; if ($3 == s || $1 == s) own[$1] = 1 }
      END {
        do { added = 0
             for (p in parent) if (!(p in own) && (parent[p] in own)) { own[p] = 1; added = 1 }
        } while (added)
        for (p in own) print p
      }'); do
    start=$(started_at "$pid") && echo "$pid:$start"
  done
}

# Of the given "pid:start" entries, those still running (same PID, same start time).
still_running() {
  local e
  for e in "$@"; do
    [ "$(started_at "${e%%:*}")" = "${e#*:}" ] && echo "$e"
  done
}

# stop_session SID GRACE: stops session SID, started by this script with setsid (its first process,
# SID, leads the process group): SIGINT to the group, up to GRACE s to end, then SIGKILL to each of
# its processes still running.
stop_session() {
  local sid=$1 grace=$2 own left e i
  own=$(own_processes "$sid")
  if [ -n "$own" ]; then
    kill -INT -- "-$sid" 2>/dev/null
    for ((i = 0; i < grace; i++)); do
      own=$(printf '%s\n' $own $(own_processes "$sid") | sort -u)   # also what started meanwhile
      left=$(still_running $own)
      [ -z "$left" ] && break
      sleep 1
    done
    left=$(still_running $own)
    if [ -n "$left" ]; then
      for e in $left; do
        kill -KILL "${e%%:*}" 2>/dev/null
      done
      for ((i = 0; i < 10; i++)); do
        left=$(still_running $left)
        [ -z "$left" ] && break
        sleep 1
      done
    fi
  fi
  wait "$sid" 2>/dev/null   # without bash's "Killed" notice
  if [ -n "$left" ]; then
    echo "  still running after the test (started by it, not stopped):"
    for e in $left; do
      ps -o pid=,args= -p "${e%%:*}" | cut -c1-120 | sed 's/^/    /'
    done
  fi
}

# run_test TEST [DIR]: one run of TEST in DIR (default: $OUT/TEST). Returns 1, without running it,
# if another simulation or behaviour tree is running.
run_test() {
  local test=$1 dir=${2:-$OUT/$1} variant answers launch runner code t0 others during start why
  OWN_SESSIONS=''
  others=$(others_running)
  if [ -n "$others" ]; then
    echo "=== $test${2:+ (${dir#"$OUT"/})}: not run: another simulation or behaviour tree is running" \
         "(not started by this script; it is left alone):"
    echo "$others" | sed 's/^/    /'
    return 1
  fi
  rm -rf "$dir"
  mkdir -p "$dir"
  read -r variant answers < <(python3 "$CHECK" plan "$test" "$dir")
  if [ -z "$variant" ]; then
    echo "=== $test: unknown test"
    return 0
  fi
  echo "=== $test${2:+ (${dir#"$OUT"/})}: variant $variant, answers: $(tr '\n' ' ' < "$answers")($(date +%H:%M:%S))"
  for start in $(seq "$STARTS"); do
    t0=$(date +%s)
    setsid ros2 launch kitchen_gazebo kitchen_tasks.launch.py gui:=false rviz:=false variant:="$variant" \
      > "$dir/launch.log" 2>&1 &
    launch=$!
    OWN_SESSIONS="$launch"
    why=''
    until grep -q "kitchen skills ready" "$dir/launch.log" && grep -q "$NAV2_ACTIVE" "$dir/launch.log"; do
      if ! kill -0 "$launch" 2>/dev/null; then
        why='the simulation ended'
      elif [ $(( $(date +%s) - t0 )) -gt "$READY_TIMEOUT" ]; then
        why='the robot skills were not ready'
      elif [ $(( $(date +%s) - t0 )) -gt "$NAV2_TIMEOUT" ] && ! grep -q "$NAV2_ACTIVE" "$dir/launch.log"; then
        why='Nav2 was not active'
      fi
      [ -n "$why" ] && break
      sleep 2
    done
    [ -z "$why" ] && break
    why="$why after $(( $(date +%s) - t0 )) s"
    if [ "$start" -eq "$STARTS" ]; then
      echo "  $why (see $dir/launch.log)"
      break
    fi
    stop_session "$launch" 30
    mv "$dir/launch.log" "$dir/launch_start_$start.log"
    echo "  $why; the simulation is started again (log of that start: $dir/launch_start_$start.log)"
  done
  if [ -z "$why" ]; then
    echo "  skills ready and Nav2 active after $(( $(date +%s) - t0 )) s; running the behaviour tree"
    t0=$(date +%s)
    setsid timeout -s INT -k 30 "$RUN_TIMEOUT" "$RUNNER" --scenario breakfast --answers "$answers" \
      --log-dir "$dir" > "$dir/runner.out" 2>&1 &
    runner=$!
    OWN_SESSIONS="$launch $runner"
    wait "$runner"
    code=$?
    echo "  runner exit code $code after $(( $(date +%s) - t0 )) s; $(grep -E '^Result' "$dir/runner.out")"
    stop_session "$runner" 5   # kitchen_interaction.py, if the runner was stopped before it could end it
    wc -l < "$dir/launch.log" > "$dir/launch_lines"
    python3 "$CHECK" poses "$dir/poses.json" > "$dir/poses.out" 2>&1
  fi
  during=$(others_running)   # another simulation that came up during the test (ours still runs)
  stop_session "$launch" 30
  others=$(printf '%s\n%s\n' "$during" "$(others_running)" | grep -v '^$' | sort -un)
  if [ -n "$others" ]; then
    echo "  WARNING: another simulation or behaviour tree ran during this test (not started by this script;" \
         "left alone). It shares the ROS domain and the Gazebo world name and may have disturbed the run:"
    echo "$others" | tee "$dir/other_processes.txt" | sed 's/^/    /'
  fi
  OWN_SESSIONS=''
  python3 "$CHECK" check "$test" "$dir" | sed 's/^/  /'
}

for test in "${TESTS[@]}"; do
  read -r base times < <(python3 "$CHECK" repeat "$test")
  if [ -n "$base" ]; then
    # A repeat test (AT11): its base test several times (run_1, run_2, ...), then the runs compared.
    rm -rf "${OUT:?}/$test"
    complete=1
    for i in $(seq "$times"); do
      run_test "$base" "$OUT/$test/run_$i" || { complete=0; break; }
    done
    [ "$complete" = 1 ] || { echo "=== the remaining tests are not run"; break; }
    echo "=== $test: $base run $times times, the runs compared"
    python3 "$CHECK" check "$test" "$OUT/$test" | sed 's/^/  /'
  else
    run_test "$test" || { echo "=== the remaining tests are not run"; break; }
  fi
done
echo
python3 "$CHECK" report "$OUT" | tee "$OUT/report.txt"
echo
echo "Results: $OUT (tables: $OUT/report.txt)"
