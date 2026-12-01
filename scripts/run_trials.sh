#!/usr/bin/env bash
# run_trials.sh: run N trials of one planner, each on a fresh simulation, and log every trial.
#   For each trial: ./scripts/run.sh --headless (simulation, Nav2, executor), the planner, and
#   scripts/trial_logger.py. The planners:
#     conventional  William's conventional_planner package (conventional_planner/), started here
#                   once the executor is up. (run.sh --planner conventional runs the baseline
#                   planner scripts/baseline_planner.py instead; trials don't use it.)
#     smart_llm     the SMART-LLM planner, started by run.sh --planner smart_llm
#   The trial ends at mission complete, at the time limit, or if the mission never starts;
#   then the simulation is stopped and the next trial begins.
# Results: results/trials.csv                (one row of metrics per trial, appended)
#          results/trials/<trial id>/         events.jsonl (everything that happened), run.log,
#                                             and planner.log (conventional only)
#
# Usage (from anywhere; ROS 2 sourced, as for run.sh):
#   ./scripts/run_trials.sh --planner conventional -n 3
#   ./scripts/run_trials.sh --planner smart_llm -n 3 --time-limit 600 --gui
#   ./scripts/run_trials.sh --planner conventional -n 3 --scenario config/mazes/e1_basic.yaml
# --scenario picks the maze (default config/scenario.yaml); its scenario.id goes into the trial id
# and the CSV's scenario column. --show also prints the simulation log (run.log) in this terminal.
# --planner smart_llm needs GEMINI_API_KEY; a .env file in the repository root is loaded if present.
# Ctrl+C stops the current trial (its row is still written, end_reason "interrupted") and the run.

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo "Run this script, do not source it:  ./scripts/run_trials.sh"
  return 1
fi

CALLER_DIR=$PWD
cd "$(dirname "$(readlink -f "$0")")/.." || exit 1   # the repository root

PY=/usr/bin/python3
PLANNER=""; N=1; LIMIT=600; RUN_ARGS=(--headless); SCENARIO=config/scenario.yaml; SHOW=0
while (($#)); do
  case "$1" in
    --planner) PLANNER=${2:-}; shift 2 ;;
    -n) N=${2:-}; shift 2 ;;
    --time-limit) LIMIT=${2:-}; shift 2 ;;
    --gui) RUN_ARGS=(); shift ;;
    --show) SHOW=1; shift ;;
    --scenario) SCENARIO=$(cd "$CALLER_DIR" && readlink -f -- "${2:-}"); shift 2 ;;
    -h|--help) sed -n '2,23p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (see ./scripts/run_trials.sh --help)"; exit 1 ;;
  esac
done
[[ $PLANNER == conventional || $PLANNER == smart_llm ]] || { echo "--planner must be conventional or smart_llm"; exit 1; }
[[ $N =~ ^[1-9][0-9]*$ ]] || { echo "-n must be a positive whole number"; exit 1; }
[[ $LIMIT =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo "--time-limit must be a number of seconds"; exit 1; }
[[ -f $SCENARIO ]] || { echo "scenario file not found: $SCENARIO"; exit 1; }
SCENARIO_ID=$($PY -c "import sys, yaml; print(yaml.safe_load(open(sys.argv[1]))['scenario']['id'])" "$SCENARIO") \
  || { echo "no scenario.id in $SCENARIO"; exit 1; }

if [[ -f .env ]]; then set -a; . ./.env; set +a; fi

say() { echo "[trials] $*"; }

if [[ $PLANNER == conventional ]]; then
  RUN_PLANNER=(--nav)                  # Nav2 + executor; the conventional planner is started below
else
  RUN_PLANNER=(--planner "$PLANNER")
fi

# The conventional planner, started once the executor listens: /team/plan is volatile, so a plan
# sent earlier is lost and the planner would only send the next one 20 s later.
start_conventional_planner() {   # start_conventional_planner <run.log>
  for ((s = 0; s < 600; s++)); do
    grep -q "executor up" "$1" 2>/dev/null && break
    sleep 1
  done
  exec env PYTHONPATH="$PWD/conventional_planner${PYTHONPATH:+:$PYTHONPATH}" \
    $PY -m conventional_planner.conventional_planner_node
}

# Background jobs of a script ignore SIGINT, so all are stopped with SIGTERM
# (run.sh cleans up on TERM; the logger writes its row on TERM).
RUN=""; LOGGER=""; PLANNER_PID=""; STOP=0
stop_trial() {
  if [[ -n $LOGGER ]]; then kill -TERM "$LOGGER" 2>/dev/null; wait "$LOGGER" 2>/dev/null; fi
  if [[ -n $PLANNER_PID ]]; then kill -TERM "$PLANNER_PID" 2>/dev/null; wait "$PLANNER_PID" 2>/dev/null; fi
  if [[ -n $RUN ]]; then kill -TERM "$RUN" 2>/dev/null; wait "$RUN" 2>/dev/null; fi
  LOGGER=""; PLANNER_PID=""; RUN=""
}
trap 'STOP=1; say "stopping..."; stop_trial' INT TERM

mkdir -p results/trials
for ((i = 1; i <= N && !STOP; i++)); do
  id="$(date +%Y%m%d_%H%M%S)_${SCENARIO_ID}_${PLANNER}_${i}"
  dir="results/trials/$id"
  mkdir -p "$dir"
  say "trial $i/$N: $id (simulation log: $dir/run.log)"

  if ((SHOW)); then          # run.log and this terminal
    ./scripts/run.sh "${RUN_ARGS[@]}" "${RUN_PLANNER[@]}" --scenario "$SCENARIO" > >(tee "$dir/run.log") 2>&1 &
  else
    ./scripts/run.sh "${RUN_ARGS[@]}" "${RUN_PLANNER[@]}" --scenario "$SCENARIO" > "$dir/run.log" 2>&1 &
  fi
  RUN=$!
  if [[ $PLANNER == conventional ]]; then
    if ((SHOW)); then
      start_conventional_planner "$dir/run.log" > >(tee "$dir/planner.log" | sed -u "s/^/[planner] /") 2>&1 &
    else
      start_conventional_planner "$dir/run.log" > "$dir/planner.log" 2>&1 &
    fi
    PLANNER_PID=$!
  fi
  $PY scripts/trial_logger.py --planner "$PLANNER" --trial-id "$id" --out-dir "$dir" \
      --csv results/trials.csv --time-limit "$LIMIT" --scenario "$SCENARIO" &
  LOGGER=$!

  wait -n "$RUN" "$LOGGER"
  if ! kill -0 "$RUN" 2>/dev/null && kill -0 "$LOGGER" 2>/dev/null; then
    say "the simulation stopped before the trial ended; see $dir/run.log"
  fi
  stop_trial
  ((STOP)) || ((i == N)) || sleep 3   # let Gazebo exit fully before the next run.sh
done

say "done. Metrics: results/trials.csv"
