#!/usr/bin/env python3
"""Trial logger: records one experiment trial and appends its metrics to results/trials.csv.

It listens to the team topics while the simulation and a planner run:
    /team/mission       mission_started / mission_complete (executor)
    /team/robot_status  each robot's task and status (executor)
    /team/plan          the plans that were sent (any planner)
    /team/planner_log   one record per planning call (SMART-LLM planner or baseline planner)
    /team/world_state   what the team knows (switch manager); logged only when more than the costs change
    /<robot>/odom       distance driven; logged once per second
Every message goes to <out-dir>/events.jsonl as {"t": wall-clock time, "topic": ..., "data": ...}.

The trial ends at mission_complete, when the time limit has passed since mission_started, when
the mission never starts, or on Ctrl+C / SIGTERM. Then one row with the metrics of the proposal
(Table 3) is appended to the CSV:
    success           every robot reached the exit within the time limit
    completion_time_s when the last robot reached the exit (executor exit times), successful trials only
    total_distance_m  summed over the robots, from odometry
    planning_time_*   wall-clock time per planning call (mean and total)
    invalid_plan_pct  proposed plans rejected by the validator / all proposed plans (an LLM retry is a proposal)
    idle_time_robot_s robot-seconds without a task (task null or WAIT), from mission start; robots that
                      have finished EXIT are not idle
    door_wait_robot_s robot-seconds spent waiting in front of a closed door (status "waiting")

Usage (from the repository root; ROS 2 sourced; use the system python3):
    python3 scripts/trial_logger.py --selftest     # check the metrics, no ROS needed
    python3 scripts/trial_logger.py --planner smart_llm --trial-id t1 --out-dir results/trials/t1
Usually started by scripts/run_trials.sh, which also starts the simulation for each trial.
"""
import argparse
import csv
import json
import math
import os
import signal
import sys
import time

MISSION_TOPIC = "/team/mission"
ROBOT_STATUS_TOPIC = "/team/robot_status"
PLAN_TOPIC = "/team/plan"
PLANNER_LOG_TOPIC = "/team/planner_log"
WORLD_STATE_TOPIC = "/team/world_state"
ODOM = "odom"

IDLE_TASKS = (None, "WAIT")
TELEPORT_M = 0.5          # an odometry jump larger than this between two messages is not driven distance
POSE_LOG_PERIOD_S = 1.0

COLUMNS = ["trial_id", "planner", "scenario", "started_at", "end_reason", "success",
           "completion_time_s", "total_distance_m", "planning_calls", "planning_time_mean_s",
           "planning_time_total_s", "plans_proposed", "plans_invalid", "invalid_plan_pct",
           "planner_errors", "idle_time_robot_s", "door_wait_robot_s", "time_limit_s", "events_file",
           "note"]   # note: filled in by hand after a trial (why it ended); empty when logged


# ------------------------------------------------------------ metrics (no ROS) --

class Trial:
    """Collects the events of one trial and decides when it is over."""

    def __init__(self, write=lambda event: None, clock=time.time, time_limit_s=600.0,
                 start_timeout_s=300.0):
        self.write, self.clock = write, clock
        self.time_limit_s, self.start_timeout_s = time_limit_s, start_timeout_s
        self.created = clock()
        self.events, self.distance = [], {}
        self.started_t = None
        self.end_reason = None
        self._last_xy, self._last_pose_log, self._ws_key = {}, {}, None

    def record(self, topic, data):
        if topic == WORLD_STATE_TOPIC:
            key = json.dumps({k: v for k, v in data.items() if k != "costs"}, sort_keys=True)
            if key == self._ws_key:
                return
            self._ws_key = key
        event = {"t": self.clock(), "topic": topic, "data": data}
        self.events.append(event)
        self.write(event)
        if topic == MISSION_TOPIC and isinstance(data, dict):
            if data.get("event") == "mission_started" and self.started_t is None:
                self.started_t = event["t"]
            elif data.get("event") == "mission_complete" and self.end_reason is None:
                self.end_reason = "mission_complete"

    def odom(self, rid, x, y):
        last = self._last_xy.get(rid)
        if last is not None:
            step = math.hypot(x - last[0], y - last[1])
            if step <= TELEPORT_M:
                self.distance[rid] = self.distance.get(rid, 0.0) + step
        self.distance.setdefault(rid, 0.0)
        self._last_xy[rid] = (x, y)
        now = self.clock()
        if now - self._last_pose_log.get(rid, -math.inf) >= POSE_LOG_PERIOD_S:
            self._last_pose_log[rid] = now
            self.record(f"/{rid}/{ODOM}", {"x": round(x, 3), "y": round(y, 3),
                                           "distance_m": round(self.distance[rid], 3)})

    def check_end(self):
        """The reason the trial is over, or None while it continues."""
        if self.end_reason is None:
            now = self.clock()
            if self.started_t is not None and now - self.started_t >= self.time_limit_s:
                self.end_reason = "time_limit"
            elif self.started_t is None and now - self.created >= self.start_timeout_s:
                self.end_reason = "never_started"
        return self.end_reason

    def stop(self, reason):
        if self.end_reason is None:
            self.end_reason = reason


def robot_time(events, t0, t_end):
    """(idle robot-seconds, door-wait robot-seconds) between t0 and t_end, from /team/robot_status."""
    idle = wait = 0.0
    last_t, state, finished = t0, {}, set()

    def add(dt):
        nonlocal idle, wait
        for rid, s in state.items():
            if rid in finished:
                continue
            if s["type"] == "waiting":
                wait += dt
            elif s["task"] in IDLE_TASKS:
                idle += dt

    for e in events:
        if e["topic"] != ROBOT_STATUS_TOPIC or not isinstance(e["data"], dict):
            continue
        t = min(max(e["t"], t0), t_end)
        add(t - last_t)
        last_t = t
        for rid, s in e["data"].items():
            task = s.get("task")
            if task is not None:
                finished.discard(rid)
            elif state.get(rid, {}).get("task") == "EXIT":
                finished.add(rid)
            state[rid] = {"task": task, "type": (s.get("status") or {}).get("type")}
    add(t_end - last_t)
    return idle, wait


def planning_stats(events):
    """Planning calls, time, proposed and rejected plans, from /team/planner_log."""
    records = [e["data"] for e in events if e["topic"] == PLANNER_LOG_TOPIC and isinstance(e["data"], dict)]
    times = [r["planning_time_s"] for r in records
             if isinstance(r.get("planning_time_s"), (int, float)) and not isinstance(r.get("planning_time_s"), bool)]
    proposed = invalid = errors = 0
    for r in records:
        if "attempts" in r:                      # SMART-LLM: every attempt is a proposed plan
            proposed += r["attempts"]
            invalid += r["attempts"] - (1 if r.get("valid") else 0)
        elif r.get("planner") == "baseline":
            proposed += 1
            invalid += bool(r.get("errors"))
        else:                                    # SMART-LLM call that failed (API or network error)
            errors += 1
    return {
        "planning_calls": len(records),
        "planning_time_mean_s": round(sum(times) / len(times), 4) if times else None,
        "planning_time_total_s": round(sum(times), 4) if times else None,
        "plans_proposed": proposed,
        "plans_invalid": invalid,
        "invalid_plan_pct": round(100.0 * invalid / proposed, 2) if proposed else None,
        "planner_errors": errors,
    }


def summarize(trial):
    """The metric columns of one finished trial."""
    events = trial.events
    complete = next((e for e in events if e["topic"] == MISSION_TOPIC and isinstance(e["data"], dict)
                     and e["data"].get("event") == "mission_complete"), None)
    exit_times = (complete["data"].get("exit_times") or {}) if complete else {}
    finish_s = max(exit_times.values()) if exit_times else None
    success = finish_s is not None and finish_s <= trial.time_limit_s

    idle = wait = None
    if trial.started_t is not None:
        t_end = complete["t"] if complete else min(trial.clock(), trial.started_t + trial.time_limit_s)
        idle, wait = robot_time(events, trial.started_t, t_end)
        idle, wait = round(idle, 2), round(wait, 2)

    return {
        "end_reason": trial.check_end() or "interrupted",
        "success": success,
        "completion_time_s": round(finish_s, 2) if success else None,
        "total_distance_m": round(sum(trial.distance.values()), 2),
        **planning_stats(events),
        "idle_time_robot_s": idle,
        "door_wait_robot_s": wait,
        "time_limit_s": trial.time_limit_s,
    }


def append_row(csv_path, row):
    new = not os.path.exists(csv_path) or os.path.getsize(csv_path) == 0
    os.makedirs(os.path.dirname(csv_path) or ".", exist_ok=True)
    with open(csv_path, "a", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        if new:
            writer.writeheader()
        writer.writerow({k: ("" if row.get(k) is None else row.get(k)) for k in COLUMNS})


# ------------------------------------------------------- self-test (no ROS) --

def selftest():
    bad = 0

    def check(name, got, want):
        nonlocal bad
        ok = got == want
        bad += not ok
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + ("" if ok else f"\n        got {got!r}, want {want!r}"))

    now = [100.0]
    clock = lambda: now[0]

    def at(t, topic, data, trial):
        now[0] = t
        trial.record(topic, data)

    def status(**tasks):
        return {rid: {"task": None if task == "-" else task,
                      "status": {"type": "waiting" if task == "CROSS:D1*" else "ok"}}
                for rid, task in tasks.items()}

    print("a successful SMART-LLM trial:")
    tr = Trial(clock=clock, time_limit_s=600)
    at(101, PLANNER_LOG_TOPIC, {"event": "plan", "valid": True, "attempts": 1, "planning_time_s": 4.0}, tr)
    at(102, MISSION_TOPIC, {"event": "mission_started"}, tr)
    at(102, ROBOT_STATUS_TOPIC, status(robot1="HOLD:S1", robot2="-"), tr)          # robot2 idle 102-110
    at(110, ROBOT_STATUS_TOPIC, status(robot1="HOLD:S1", robot2="CROSS:D1*"), tr)  # robot2 waits 110-115
    at(115, ROBOT_STATUS_TOPIC, status(robot1="HOLD:S1", robot2="CROSS:D1"), tr)
    at(120, PLANNER_LOG_TOPIC, {"event": "plan", "valid": True, "attempts": 2, "planning_time_s": 6.0}, tr)
    at(121, PLANNER_LOG_TOPIC, {"event": "plan", "valid": False, "errors": ["Timeout"],
                                "planning_time_s": 60.0}, tr)
    at(130, ROBOT_STATUS_TOPIC, status(robot1="EXIT", robot2="EXIT"), tr)
    at(140, ROBOT_STATUS_TOPIC, status(robot1="-", robot2="EXIT"), tr)            # robot1 done, not idle
    for t, x in ((140, 0.0), (141, 0.3), (142, 0.6), (143, 5.0), (144, 5.2)):
        now[0] = t
        tr.odom("robot1", x, 0.0)
    at(150, MISSION_TOPIC, {"event": "mission_complete", "exit_times": {"robot1": 38.0, "robot2": 47.5}}, tr)
    row = summarize(tr)
    check("ends at mission_complete", row["end_reason"], "mission_complete")
    check("success, completion time = last exit time", (row["success"], row["completion_time_s"]), (True, 47.5))
    check("idle and door wait (robot-seconds)", (row["idle_time_robot_s"], row["door_wait_robot_s"]), (8.0, 5.0))
    check("distance skips an odometry jump (teleport)", row["total_distance_m"], 0.8)
    check("planning calls, mean and total time", (row["planning_calls"], row["planning_time_mean_s"],
                                                   row["planning_time_total_s"]), (3, 23.3333, 70.0))
    check("proposed / invalid / %: a retry counts as a rejected proposal",
          (row["plans_proposed"], row["plans_invalid"], row["invalid_plan_pct"]), (3, 1, 33.33))
    check("a failed API call is a planner error", row["planner_errors"], 1)

    print("baseline planner records:")
    tr = Trial(clock=clock)
    at(200, PLANNER_LOG_TOPIC, {"planner": "baseline", "errors": [], "planning_time_s": 0.002}, tr)
    at(201, PLANNER_LOG_TOPIC, {"planner": "baseline", "errors": ["CROSS:D1 but door D1 is closed"],
                                "planning_time_s": 0.004}, tr)
    row = summarize(tr)
    check("one proposal per record, rejected when it has errors",
          (row["plans_proposed"], row["plans_invalid"], row["invalid_plan_pct"]), (2, 1, 50.0))
    check("planning time", row["planning_time_total_s"], 0.006)

    print("how a trial ends:")
    tr = Trial(clock=clock, time_limit_s=600, start_timeout_s=300)
    now[0] = 300
    check("running", tr.check_end(), None)
    at(301, MISSION_TOPIC, {"event": "mission_started"}, tr)
    at(301, ROBOT_STATUS_TOPIC, status(robot1="-"), tr)
    now[0] = 901
    check("time limit after mission_started", tr.check_end(), "time_limit")
    row = summarize(tr)
    check("time limit: no success, idle counted up to the limit",
          (row["success"], row["completion_time_s"], row["idle_time_robot_s"]), (False, None, 600.0))
    tr = Trial(clock=clock, start_timeout_s=300)
    now[0] += 300
    check("no mission_started in time", tr.check_end(), "never_started")
    tr = Trial(clock=clock)
    tr.stop("interrupted")
    check("stopped by a signal", summarize(tr)["end_reason"], "interrupted")

    print("world state is logged only when more than the costs change:")
    tr = Trial(clock=clock)
    tr.record(WORLD_STATE_TOPIC, {"rooms": ["1,1"], "costs": {"robot1": {"EXIT": 3.0}}})
    tr.record(WORLD_STATE_TOPIC, {"rooms": ["1,1"], "costs": {"robot1": {"EXIT": 2.9}}})
    tr.record(WORLD_STATE_TOPIC, {"rooms": ["1,1", "1,2"], "costs": {}})
    check("2 of 3 world states logged", len(tr.events), 2)

    print("CSV:")
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "results", "trials.csv")
        append_row(path, {"trial_id": "a", "success": True, "completion_time_s": None})
        append_row(path, {"trial_id": "b", "success": False})
        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
        check("one header, one row per trial, empty cell for None",
              [(r["trial_id"], r["success"], r["completion_time_s"]) for r in rows],
              [("a", "True", ""), ("b", "False", "")])

    print("ALL PASS" if bad == 0 else f"{bad} FAILED")
    return bad == 0


# ----------------------------------------------------------------- ROS 2 node --

def run(args):
    import rclpy
    import yaml
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    with open(args.scenario) as f:
        sc = yaml.safe_load(f)
    robots = [r["id"] for r in sc["robots"]]
    os.makedirs(args.out_dir, exist_ok=True)
    events_path = os.path.join(args.out_dir, "events.jsonl")
    events_file = open(events_path, "w")

    def write(event):
        events_file.write(json.dumps(event) + "\n")
        events_file.flush()

    trial = Trial(write, time_limit_s=args.time_limit, start_timeout_s=args.start_timeout)
    started_at = time.strftime("%Y-%m-%dT%H:%M:%S")
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: trial.stop("interrupted"))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("trial_logger")
    latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def json_topic(topic, qos):
        def on_msg(msg):
            try:
                data = json.loads(msg.data)
            except json.JSONDecodeError:
                data = {"unparsed": msg.data}
            trial.record(topic, data)
        node.create_subscription(String, topic, on_msg, qos)

    json_topic(MISSION_TOPIC, latched)          # these publishers are transient local
    json_topic(ROBOT_STATUS_TOPIC, latched)
    json_topic(WORLD_STATE_TOPIC, latched)
    json_topic(PLAN_TOPIC, 10)                  # these are volatile
    json_topic(PLANNER_LOG_TOPIC, 10)
    for rid in robots:
        node.create_subscription(
            Odometry, f"/{rid}/{ODOM}",
            lambda msg, rid=rid: trial.odom(rid, msg.pose.pose.position.x, msg.pose.pose.position.y),
            qos_profile_sensor_data)

    print(f"[trial] {args.trial_id}: logging to {events_path}; time limit {args.time_limit:g} s "
          f"after mission start", flush=True)
    while trial.check_end() is None:
        rclpy.spin_once(node, timeout_sec=0.2)

    row = {"trial_id": args.trial_id, "planner": args.planner,
           "scenario": (sc.get("scenario") or {}).get("id"), "started_at": started_at,
           "events_file": events_path, **summarize(trial)}
    append_row(args.csv, row)
    events_file.close()
    print(f"[trial] {args.trial_id} ended ({row['end_reason']}): success={row['success']}, "
          f"completion={row['completion_time_s']} s, distance={row['total_distance_m']} m, "
          f"planning total={row['planning_time_total_s']} s, invalid={row['invalid_plan_pct']} %, "
          f"idle={row['idle_time_robot_s']} robot-s. Row added to {args.csv}", flush=True)
    node.destroy_node()
    rclpy.shutdown()


def main():
    if sys.argv[1:] == ["--selftest"]:
        sys.exit(0 if selftest() else 1)
    ap = argparse.ArgumentParser(description="Record one trial and append its metrics to a CSV.")
    ap.add_argument("--planner", required=True, help="planner name for the CSV (conventional, smart_llm)")
    ap.add_argument("--trial-id", required=True)
    ap.add_argument("--out-dir", required=True, help="events.jsonl is written here")
    ap.add_argument("--csv", default="results/trials.csv")
    ap.add_argument("--scenario", default="config/scenario.yaml")
    ap.add_argument("--time-limit", type=float, default=600.0, help="seconds after mission start")
    ap.add_argument("--start-timeout", type=float, default=300.0,
                    help="seconds to wait for mission start (the simulation and Nav2 boot first)")
    run(ap.parse_args())


if __name__ == "__main__":
    main()
