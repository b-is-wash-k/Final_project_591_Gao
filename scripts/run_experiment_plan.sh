#!/usr/bin/env bash
# run_experiment_plan.sh: run the whole experiment table, one trial at a time, and keep a log.
#   Order: Maze 1..4 (config/mazes/e1_basic, e2_reallocation, e3_disruption, e4_cooperation);
#   for each maze 3 trials with the LLM planner (smart_llm), then 3 with the conventional planner.
#   Each trial is one ./scripts/run_trials.sh run (fresh simulation + trial logger).
#   A trial is DONE when it ended with mission_complete or time_limit (failed trials are kept, as
#   the proposal says). An interrupted or never-started trial is run again. Running this script
#   again continues with the first trial that isn't done, so it can be stopped at any time.
#
# Usage (from anywhere):
#   ./scripts/run_experiment_plan.sh                  # headless (fastest)
#   ./scripts/run_experiment_plan.sh --gui            # with the Gazebo window (for recording)
#   ./scripts/run_experiment_plan.sh --gui --pause    # also wait for Enter before each trial
#   ./scripts/run_experiment_plan.sh --status         # only print the table
#   ./scripts/run_experiment_plan.sh --only smart_llm # only the LLM trials (or: conventional)
#   ./scripts/run_experiment_plan.sh --restart        # start a new table (trials before now no longer count)
# Options: --trials N (default 3), --time-limit S (default 600), --cooldown S (pause before an LLM
#   trial, so the free-tier per-minute quota recovers; default 30).
# Output (results/):
#   experiment_plan.log             everything this script printed, with times (appended)
#   experiment_table.csv / .md      the table (+ summary and trial ids), rebuilt after every trial
#   trials.csv, trials/<trial id>/  per-trial metrics and logs (run.log, events.jsonl)
# The computer is kept awake while it runs (systemd-inhibit). Ctrl+C stops the current trial
# (its row is written as "interrupted", so it will be run again) and ends the plan.

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
  echo "Run this script, do not source it:  ./scripts/run_experiment_plan.sh"
  return 1
fi

cd "$(dirname "$(readlink -f "$0")")/.." || exit 1   # the repository root

PY=/usr/bin/python3
MAZES=(e1_basic e2_reallocation e3_disruption e4_cooperation)
PLANNERS=(smart_llm conventional)
TRIALS=3; LIMIT=600; COOLDOWN=30; GUI=0; PAUSE=0; STATUS=0; RESTART=0; ONLY=""
ARGS=("$@")
while (($#)); do
  case "$1" in
    --gui) GUI=1; shift ;;
    --pause) PAUSE=1; shift ;;
    --status) STATUS=1; shift ;;
    --restart) RESTART=1; shift ;;
    --only) ONLY=${2:-}; shift 2 ;;
    --trials) TRIALS=${2:-}; shift 2 ;;
    --time-limit) LIMIT=${2:-}; shift 2 ;;
    --cooldown) COOLDOWN=${2:-}; shift 2 ;;
    -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (see --help)"; exit 1 ;;
  esac
done
[[ -z $ONLY || $ONLY == smart_llm || $ONLY == conventional ]] || { echo "--only must be smart_llm or conventional"; exit 1; }
[[ $TRIALS =~ ^[1-9][0-9]*$ && $COOLDOWN =~ ^[0-9]+$ && $LIMIT =~ ^[0-9]+$ ]] || { echo "--trials, --cooldown and --time-limit take whole numbers"; exit 1; }
[[ -n $ONLY ]] && PLANNERS=("$ONLY")

mkdir -p results
MARKER=results/experiment_plan.started
LOG=results/experiment_plan.log

if ((STATUS)); then
  [[ -f $MARKER ]] || echo "(the plan has not started yet: this counts every trial in results/trials.csv)"
  $PY scripts/experiment_table.py
  echo; echo "Table files: results/experiment_table.csv and results/experiment_table.md"
  exit 0
fi

# Keep the computer awake for the whole plan (a suspend in the middle cuts the ROS network).
if [[ -z ${EXPERIMENT_PLAN_INHIBITED:-} ]]; then
  if command -v systemd-inhibit >/dev/null \
      && systemd-inhibit --what=sleep:idle --who="escape-maze" --why="check" true 2>/dev/null; then
    exec env EXPERIMENT_PLAN_INHIBITED=1 systemd-inhibit --what=sleep:idle --who="escape-maze" \
      --why="experiment trials" "$0" "${ARGS[@]}"
  fi
  echo "[plan] WARNING: could not block sleep (systemd-inhibit); turn off automatic suspend yourself"
fi

exec > >(tee -a "$LOG") 2>&1        # everything below goes to the terminal and the log
say() { echo "[plan $(date '+%Y-%m-%d %H:%M:%S')] $*"; }

if ((RESTART)) || [[ ! -f $MARKER ]]; then
  date '+%Y-%m-%dT%H:%M:%S' > "$MARKER"
  say "new experiment table: trials started from $(cat "$MARKER") on count"
fi

say "=================================================================="
say "experiment plan start: mazes ${MAZES[*]}; planners ${PLANNERS[*]}; $TRIALS trials each"
say "options: gui=$GUI pause=$PAUSE time_limit=${LIMIT}s llm_cooldown=${COOLDOWN}s; counting trials since $(cat "$MARKER")"
if git rev-parse --git-dir >/dev/null 2>&1; then
  say "git: $(git rev-parse --abbrev-ref HEAD) $(git rev-parse --short HEAD)$(git diff --quiet || echo ' (+ local changes)')"
fi

# Checks before anything starts
if pgrep -f "gz sim" >/dev/null; then
  say "a Gazebo (gz sim) is already running. Close it first (Ctrl+C in its terminal, or: pkill -f 'gz sim')."
  exit 1
fi
if [[ " ${PLANNERS[*]} " == *" smart_llm "* ]]; then
  if ! grep -q '^GEMINI_API_KEY=.\+' .env 2>/dev/null; then
    say "the LLM trials need the Gemini key in .env (GEMINI_API_KEY=...); see the README"
    exit 1
  fi
  if ! $PY -c "import google.genai" 2>/dev/null; then
    say "the LLM trials need the Gemini library:  $PY -m pip install --user --break-system-packages google-genai"
    exit 1
  fi
  say "LLM model: $(grep -m1 -E '^\s*model:' smart_llm_planner/config/smart_llm_planner.yaml | awk '{print $2}')"
fi

STOP=0
trap 'STOP=1' INT TERM
RUN_ARGS=(); ((GUI)) && RUN_ARGS+=(--gui)
LAST=""

for maze in "${MAZES[@]}"; do
  for planner in "${PLANNERS[@]}"; do
    attempts=0
    while ((!STOP)); do
      done_n=$($PY scripts/experiment_table.py --count "$maze" "$planner")
      ((done_n >= TRIALS)) && break
      if ((attempts >= TRIALS + 2)); then
        say "$maze / $planner: $attempts attempts did not finish all trials; moving on (see the run logs)"
        break
      fi
      attempts=$((attempts + 1))
      trial=$((done_n + 1))
      label="$maze / $planner / trial $trial of $TRIALS"

      if [[ $planner == smart_llm && $LAST == smart_llm && $COOLDOWN -gt 0 ]]; then
        say "waiting ${COOLDOWN}s so the free-tier per-minute quota recovers"
        sleep "$COOLDOWN"
      fi
      if ((PAUSE)); then
        say "next: $label. Press Enter to start it (start your recording), or Ctrl+C to stop."
        read -r < /dev/tty || STOP=1
        ((STOP)) && break
      fi

      say "START $label"
      ./scripts/run_trials.sh --planner "$planner" -n 1 --time-limit "$LIMIT" \
          --scenario "config/mazes/$maze.yaml" "${RUN_ARGS[@]}"
      LAST=$planner
      tid=$(tail -n 1 results/trials.csv 2>/dev/null | cut -d, -f1)
      line=$(tail -n 1 results/trials.csv 2>/dev/null | cut -d, -f5-7)
      say "END   $label: trial id $tid; end reason, success, time: $line"

      # A free-tier DAILY quota can't be waited out within the plan: stop and resume later.
      if [[ $planner == smart_llm && -f results/trials/$tid/run.log ]] \
          && grep -q "PerDay" "results/trials/$tid/run.log"; then
        say "the Gemini DAILY free-tier quota is used up (see results/trials/$tid/run.log)."
        say "Run this script again tomorrow (or with another key) to continue; --only conventional runs the rest now."
        STOP=1
      fi
      $PY scripts/experiment_table.py > /dev/null
      sleep 3
    done
    ((STOP)) && break
  done
  ((STOP)) && break
done

echo
$PY scripts/experiment_table.py
echo
if ((STOP)); then
  say "plan stopped. Run the same command again to continue with the next trial that isn't done."
else
  say "plan finished."
fi
say "table: results/experiment_table.csv and results/experiment_table.md; log: $LOG"
