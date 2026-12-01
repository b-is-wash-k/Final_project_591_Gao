#!/usr/bin/env python3
"""Experiment table: results/trials.csv -> the team's table, one row per trial, as CSV and Markdown.

    Maze | Planner | Trial | Success (Y/N) | Speed (s) | Total Distance (m) | Planning Time (s) |
    Invalid Plans (%) | Idle time (s) | Trial Done?

Maze 1-4 = config/mazes/e1_basic, e2_reallocation, e3_disruption, e4_cooperation.
Planner LLM = smart_llm, Conventional = conventional. 3 trials each, LLM first (the run order of
scripts/run_experiment_plan.sh).
  - A trial is DONE when it ended with mission_complete or time_limit (a failed trial is kept, as
    the proposal says); interrupted or never-started trials don't count and are run again.
  - Only trials started at or after the plan's start time (results/experiment_plan.started) count,
    so earlier test runs in trials.csv are ignored.
  - Speed = completion time (successful trials only); Planning Time = mean wall-clock time per
    planning call; Idle time = robot-seconds without a task.

Usage (from the repository root):
    python3 scripts/experiment_table.py                        # write results/experiment_table.{csv,md}, print it
    python3 scripts/experiment_table.py --count e1_basic smart_llm   # number of DONE trials of that pair
    python3 scripts/experiment_table.py --selftest
"""
import csv
import io
import statistics
import sys
from pathlib import Path

MAZES = [("Maze 1", "e1_basic"), ("Maze 2", "e2_reallocation"), ("Maze 3", "e3_disruption"),
         ("Maze 4", "e4_cooperation")]
PLANNERS = [("LLM", "smart_llm"), ("Conventional", "conventional")]
TRIALS = 3
DONE = {"mission_complete", "time_limit"}
COLUMNS = ["Maze", "Planner", "Trial", "Success (Y/N)", "Speed (s)", "Total Distance (m)",
           "Planning Time (s)", "Invalid Plans (%)", "Idle time (s)", "Trial Done?"]
RESULTS = Path("results")
MARKER = RESULTS / "experiment_plan.started"


def load(csv_text, since=""):
    """Rows of trials.csv started at or after `since` (ISO time, same format as started_at)."""
    return [r for r in csv.DictReader(io.StringIO(csv_text)) if (r.get("started_at") or "") >= since]


def done_trials(rows, scenario, planner):
    """The DONE trials of one maze and planner, oldest first."""
    return sorted((r for r in rows if r["scenario"] == scenario and r["planner"] == planner
                   and r["end_reason"] in DONE), key=lambda r: r["started_at"])


def number(value, digits=1):
    if value in ("", None):
        return ""
    v = float(value)
    return f"{v:.4f}" if 0 < abs(v) < 0.01 else f"{v:.{digits}f}"


def table_rows(rows, trials=TRIALS):
    """[(the table row as a dict, the trial's csv row or None)] in run order."""
    out = []
    for maze, scenario in MAZES:
        for name, planner in PLANNERS:
            done = done_trials(rows, scenario, planner)
            for k in range(1, trials + 1):
                r = done[k - 1] if k <= len(done) else None
                out.append(({
                    "Maze": maze, "Planner": name, "Trial": k,
                    "Success (Y/N)": "" if r is None else ("Y" if r["success"] == "True" else "N"),
                    "Speed (s)": "" if r is None or r["success"] != "True" else number(r["completion_time_s"]),
                    "Total Distance (m)": "" if r is None else number(r["total_distance_m"]),
                    "Planning Time (s)": "" if r is None else number(r["planning_time_mean_s"], 2),
                    "Invalid Plans (%)": "" if r is None else number(r["invalid_plan_pct"]),
                    "Idle time (s)": "" if r is None else number(r["idle_time_robot_s"]),
                    "Trial Done?": "TRUE" if r is not None else "FALSE",
                }, r))
    return out


def summary_rows(rows):
    """Per maze and planner: success rate and means (the numbers for the report)."""
    def mean(rs, key):
        vals = [float(r[key]) for r in rs if r[key] not in ("", None)]
        return number(statistics.mean(vals), 2) if vals else ""
    out = []
    for maze, scenario in MAZES:
        for name, planner in PLANNERS:
            rs = done_trials(rows, scenario, planner)[:TRIALS]
            ok = [r for r in rs if r["success"] == "True"]
            out.append([maze, name, f"{len(ok)}/{len(rs)}", mean(ok, "completion_time_s"),
                        mean(rs, "total_distance_m"), mean(rs, "planning_time_mean_s"),
                        mean(rs, "planning_time_total_s"), mean(rs, "invalid_plan_pct"),
                        mean(rs, "idle_time_robot_s"), str(sum(int(r["planner_errors"] or 0) for r in rs))])
    return out


def markdown(rows, since):
    t = table_rows(rows)
    lines = [f"# Experiment table", "", f"Trials started since {since or 'the beginning'}; "
             f"{sum(1 for row, _ in t if row['Trial Done?'] == 'TRUE')}/{len(t)} done.", "",
             "| " + " | ".join(COLUMNS) + " |", "|" + "---|" * len(COLUMNS)]
    lines += ["| " + " | ".join(str(row[c]) for c in COLUMNS) + " |" for row, _ in t]
    lines += ["", "## Summary (mean over the trials; Speed over successful trials only)", "",
              "| Maze | Planner | Success | Speed (s) | Distance (m) | Planning time per call (s) | "
              "Planning time total (s) | Invalid plans (%) | Idle (robot-s) | API errors |",
              "|---|---|---|---|---|---|---|---|---|---|"]
    lines += ["| " + " | ".join(s) + " |" for s in summary_rows(rows)]
    lines += ["", "## Trial ids (logs in results/trials/<trial id>/)", "",
              "| Maze | Planner | Trial | Trial id | End | API errors |", "|---|---|---|---|---|---|"]
    lines += [f"| {row['Maze']} | {row['Planner']} | {row['Trial']} | {r['trial_id']} | {r['end_reason']} | "
              f"{r['planner_errors'] or 0} |" for row, r in t if r is not None]
    return "\n".join(lines) + "\n"


def write(rows, since):
    RESULTS.mkdir(exist_ok=True)
    with open(RESULTS / "experiment_table.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=COLUMNS)
        w.writeheader()
        for row, _ in table_rows(rows):
            w.writerow(row)
    (RESULTS / "experiment_table.md").write_text(markdown(rows, since))


def print_table(rows):
    t = table_rows(rows)
    widths = {c: max(len(c), *(len(str(row[c])) for row, _ in t)) for c in COLUMNS}
    print("  ".join(c.ljust(widths[c]) for c in COLUMNS))
    for row, _ in t:
        print("  ".join(str(row[c]).ljust(widths[c]) for c in COLUMNS))


def selftest():
    header = ("trial_id,planner,scenario,started_at,end_reason,success,completion_time_s,total_distance_m,"
              "planning_calls,planning_time_mean_s,planning_time_total_s,plans_proposed,plans_invalid,"
              "invalid_plan_pct,planner_errors,idle_time_robot_s,door_wait_robot_s,time_limit_s,events_file\n")
    text = header + "\n".join([
        "old,smart_llm,e1_basic,2026-12-01T09:00:00,mission_complete,True,50,20,5,3,15,5,0,0,0,1,0,600,x",
        "a,smart_llm,e1_basic,2026-12-01T11:00:00,mission_complete,True,80.25,26.5,9,3.1,27.9,10,1,10,2,15,3,600,x",
        "b,smart_llm,e1_basic,2026-12-01T11:05:00,interrupted,False,,3,1,3,3,1,0,0,0,0,0,600,x",
        "c,smart_llm,e1_basic,2026-12-01T11:08:00,time_limit,False,,40,30,3,90,31,2,6.5,7,200,9,600,x",
        "d,conventional,e1_basic,2026-12-01T11:20:00,mission_complete,True,90.3,26.5,30,0.0001,0.003,30,0,0,0,14.4,2,600,x",
    ]) + "\n"
    rows = load(text, since="2026-12-01T10:00:00")
    t = table_rows(rows)
    bad = 0

    def check(name, got, want):
        nonlocal bad
        ok = got == want
        bad += not ok
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + ("" if ok else f": got {got!r}, want {want!r}"))

    check("a trial before the plan started is ignored", [r["trial_id"] for _, r in t if r], ["a", "c", "d"])
    check("Maze 1 LLM trial 1: success, speed, planning time",
          [t[0][0][c] for c in ("Success (Y/N)", "Speed (s)", "Planning Time (s)", "Trial Done?")],
          ["Y", "80.2", "3.10", "TRUE"])
    check("an interrupted trial doesn't count; the time-limit one is trial 2 (failed, no speed)",
          [t[1][0][c] for c in ("Success (Y/N)", "Speed (s)", "Total Distance (m)", "Trial Done?")],
          ["N", "", "40.0", "TRUE"])
    check("trial 3 not run yet", (t[2][0]["Success (Y/N)"], t[2][0]["Trial Done?"]), ("", "FALSE"))
    check("conventional rows come after the LLM rows", (t[3][0]["Planner"], t[3][0]["Planning Time (s)"]),
          ("Conventional", "0.0001"))
    check("24 rows, Maze 4 Conventional last", (len(t), t[-1][0]["Maze"], t[-1][0]["Planner"]),
          (24, "Maze 4", "Conventional"))
    check("count of done trials", len(done_trials(rows, "e1_basic", "smart_llm")), 2)
    check("summary: success 1/2, API errors 9", summary_rows(rows)[0][2:3] + summary_rows(rows)[0][-1:], ["1/2", "9"])
    print("ALL PASS" if bad == 0 else f"{bad} FAILED")
    return bad == 0


def main(argv):
    if argv == ["--selftest"]:
        return 0 if selftest() else 1
    since = MARKER.read_text().strip() if MARKER.exists() else ""
    text = (RESULTS / "trials.csv").read_text() if (RESULTS / "trials.csv").exists() else ""
    rows = load(text, since) if text else []
    if len(argv) == 3 and argv[0] == "--count":
        print(len(done_trials(rows, argv[1], argv[2])))
        return 0
    if argv:
        print(__doc__)
        return 2
    write(rows, since)
    print_table(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
