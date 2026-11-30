#!/usr/bin/env python3
"""Plan executor: turns the planner's task for each robot into Nav2 goals.

    /team/plan (from ANY planner)  ->  executor  ->  /<robot>/navigate_to_pose (Nav2)
    /team/world_state              ->  executor  ->  /team/robot_status -> switch manager -> world state
                                       executor  ->  /team/mission (mission start / complete, for experiments)

Input: the planner output of docs/communication_standards.md, a std_msgs/String with JSON
like {"robot1": "HOLD:S1", "robot2": "CROSS:D1"}. Every planner (the baseline planner, the
SMART-LLM planner, a hand-written plan from test_helpers.sh) uses this same topic and format.

What each task means for a robot:
  ACTIVATE:<S>  drive onto the switch pad; done once the switch is active.
  HOLD:<S>      drive onto the pad and stay there; never "done" (the planner moves it on).
  CROSS:<D>     drive through the door into the room on the other side; done once past it.
                If the door is closed, wait in front of it (status "waiting") until it opens.
                This also works for a door whose other side is still UNKNOWN (exploring).
  EXIT          drive to a free spot next to the exit; done when there.
  WAIT          stop and do nothing.
When a task is done, the robot's "task" goes back to null in /team/robot_status (and so in the
world state), which tells the planners to replan. A task that is re-sent keeps the current goal.
A finished task that is re-sent is ignored until the world state shows it finished (the planner
may not have seen that yet); after that it is a new request (CROSS again = cross back). EXIT is
also ignored while the robot is still parked at the exit. After MAX_NAV_FAILURES Nav2 failures
in a row a task is given up: its task goes back to null, so the planner replans.

Safety interlock, whatever the planner says: a robot holding a switch stays on it while another
robot is in the opening of a door that would close without that switch.

Positions: the executor decides with each robot's TRUE pose from Gazebo (/world/<world>/pose/info,
as the switch manager does). Nav2 knows only odometry, which is off after a bump or wheel slip, so
every goal is shifted into the robot's odometry frame and re-sent when that drift changes; a robot
that is truly stuck for STUCK_S counts as a Nav2 failure. Without Gazebo's Python bindings it falls
back to odometry.

The executor drives the real robot, so it may use the true geometry in config/scenario.yaml
(where a door is and which rooms it joins). The planners only ever see the world state.

Usage (from the repository root; use the system python3):
    python3 scripts/executor.py --selftest            # check the task logic, no ROS or Gazebo needed
    python3 scripts/executor.py config/scenario.yaml  # run (Gazebo, robots and Nav2 must be up)
"""
import json
import math
import sys
import time

import yaml

from world_state import room_of

ROBOT_STATUS_TOPIC = "/team/robot_status"
PLAN_TOPIC = "/team/plan"
WORLD_STATE_TOPIC = "/team/world_state"
MISSION_TOPIC = "/team/mission"

CROSS_BEYOND_M = 0.9      # CROSS goal: this far past the door center, inside the far room
CROSS_STAGING_M = 0.9     # waiting spot: this far in front of a closed door
CROSS_DONE_M = 0.6        # CROSS is done once the robot center is this far past the door center
CROSS_COMMITTED_M = 0.2   # closer than this to the door plane: keep going even if the door closes
DOORWAY_HALF_WIDTH_M = 1.0  # a robot this close to a door center, along the wall, is "in the doorway"
WALL_MARGIN_M = 0.4       # goals stay at least this far from a room's walls
EXIT_SLOT_RADIUS_M = 0.6  # robots park on a circle of this radius around the exit
EXIT_SLOT_SPACING_M = 0.6 # minimum distance between two parked robots
EXIT_STAY_M = 0.5         # a finished EXIT re-sent while the robot is this close to its spot is ignored
REACHED_M = 0.25          # "at the goal" when this close (Nav2's goal tolerance is 0.12 m)
ACTIVATE_GIVE_UP_S = 5.0  # ACTIVATE ends this long after reaching the pad even if the switch stays off
MAX_NAV_FAILURES = 3      # Nav2 failures in a row before a task is given up
STEP_HZ = 5
STATUS_PERIOD_S = 1.0     # /team/robot_status is re-sent at least this often
REGOAL_M = 0.15           # an active Nav2 goal is re-sent when the robot's odometry drift moves it this much
STUCK_S, STUCK_M = 12.0, 0.05   # a robot with an active goal that truly moved less than STUCK_M in STUCK_S is stuck


# --------------------------------------------------------- task logic (no ROS) --

def parse_task(task_id):
    """"HOLD:S1" -> ("HOLD", "S1"); "EXIT" -> ("EXIT", None); anything else -> (None, None)."""
    if not isinstance(task_id, str):
        return None, None
    kind, _, target = task_id.partition(":")
    if kind == "EXIT" and not target:
        return "EXIT", None
    if kind in ("ACTIVATE", "HOLD", "CROSS") and target:
        return kind, target
    return None, None


def check_task(task_id, sc):
    """None if the task id can be executed in this scenario, else the reason it can't."""
    kind, target = parse_task(task_id)
    if kind is None:
        return f"unknown task id {task_id!r}"
    if kind in ("ACTIVATE", "HOLD") and not any(s["id"] == target for s in sc["switches"]):
        return f"no switch {target!r} in the scenario"
    if kind == "CROSS" and not any(d["id"] == target for d in sc["doors"]):
        return f"no door {target!r} in the scenario"
    return None


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def to_odometry_frame(xy, true_pose, odom_pose):
    """A point in true world coordinates -> the same point as the robot's odometry sees it.

    Nav2 locates each robot by odometry only (a fixed map -> odom transform at its start pose), so
    after a bump or wheel slip it thinks it is somewhere else. The executor decides with the TRUE
    pose (from Gazebo, like the switch manager) and shifts every Nav2 goal by the robot's current
    drift, so Nav2 still drives the robot to the right place.
    true_pose, odom_pose: (x, y, yaw) of the robot, true and as odometry sees it (map frame).
    """
    tx, ty, tyaw = true_pose
    ox, oy, oyaw = odom_pose
    turn = oyaw - tyaw
    dx, dy = xy[0] - tx, xy[1] - ty
    return (ox + math.cos(turn) * dx - math.sin(turn) * dy, oy + math.sin(turn) * dx + math.cos(turn) * dy)


def room_by_id(sc, room_id):
    return next(r for r in sc["rooms"] if r["id"] == room_id)


def clamp_into(room, xy, margin=WALL_MARGIN_M):
    """xy moved inside the room's bounds, at least `margin` from every wall."""
    x0, y0, x1, y1 = room["bounds"]
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    lo_x, hi_x = (x0 + margin, x1 - margin) if x1 - x0 > 2 * margin else (cx, cx)
    lo_y, hi_y = (y0 + margin, y1 - margin) if y1 - y0 > 2 * margin else (cy, cy)
    return (min(max(xy[0], lo_x), hi_x), min(max(xy[1], lo_y), hi_y))


def into_room(door_xy, room):
    """Unit vector from a door center into the room, perpendicular to the wall the door is in.

    The door is in the room wall nearest to its center.
    """
    x, y = door_xy
    x0, y0, x1, y1 = room["bounds"]
    walls = [(abs(x - x0), (1.0, 0.0)), (abs(x - x1), (-1.0, 0.0)),
             (abs(y - y0), (0.0, 1.0)), (abs(y - y1), (0.0, -1.0))]
    return min(walls)[1]


def cross_plan(door, robot_xy, sc):
    """How to cross `door` from where the robot is now.

    Returns {"near", "far": room ids, "normal": unit vector into the far room,
             "staging": waiting spot in front of the door, "beyond": goal in the far room}.
    The far room is the connected room the robot is NOT in. A robot in neither room counts
    as being on the side of the room whose center is closer.
    """
    a, b = door["connects"]
    here = room_of(robot_xy, sc["rooms"])
    if here == b:
        near, far = b, a
    elif here == a:
        near, far = a, b
    else:
        def center(rid):
            x0, y0, x1, y1 = room_by_id(sc, rid)["bounds"]
            return ((x0 + x1) / 2, (y0 + y1) / 2)
        near, far = (a, b) if dist(robot_xy, center(a)) <= dist(robot_xy, center(b)) else (b, a)
    door_xy = (door["pose"][0], door["pose"][1])
    n = into_room(door_xy, room_by_id(sc, far))
    staging = clamp_into(room_by_id(sc, near),
                         (door_xy[0] - n[0] * CROSS_STAGING_M, door_xy[1] - n[1] * CROSS_STAGING_M))
    beyond = clamp_into(room_by_id(sc, far),
                        (door_xy[0] + n[0] * CROSS_BEYOND_M, door_xy[1] + n[1] * CROSS_BEYOND_M))
    return {"near": near, "far": far, "normal": n, "staging": staging, "beyond": beyond}


def progress_past(door, plan, robot_xy):
    """Signed distance (m) of the robot center past the door center, toward the far room."""
    n = plan["normal"]
    return (robot_xy[0] - door["pose"][0]) * n[0] + (robot_xy[1] - door["pose"][1]) * n[1]


def cross_action(door_open, progress):
    """What a crossing robot does next: "done", "beyond" (drive through) or "staging" (wait)."""
    if progress >= CROSS_DONE_M:
        return "done"
    if door_open or progress > -CROSS_COMMITTED_M:
        return "beyond"          # open, or already in the doorway: keep going
    return "staging"


def exit_slot(exit_xy, robot_xy, taken, room):
    """A parking spot next to the exit for a robot arriving from robot_xy.

    Spots lie on a circle around the exit, starting with the side the robot comes from, and
    keep EXIT_SLOT_SPACING_M from spots other robots have already taken.
    """
    base = math.atan2(robot_xy[1] - exit_xy[1], robot_xy[0] - exit_xy[0])
    for k in range(0, 13):
        turn = math.radians(30 * ((k + 1) // 2)) * (1 if k % 2 else -1)
        a = base + turn
        spot = clamp_into(room, (exit_xy[0] + EXIT_SLOT_RADIUS_M * math.cos(a),
                                 exit_xy[1] + EXIT_SLOT_RADIUS_M * math.sin(a)), margin=0.35)
        if all(dist(spot, t) >= EXIT_SLOT_SPACING_M for t in taken):
            return spot
    return clamp_into(room, exit_xy, margin=0.35)


def in_doorway(door, xy, sc):
    """True if a robot at xy is in the door's opening, where a closing gate would hit it."""
    n = into_room((door["pose"][0], door["pose"][1]), room_by_id(sc, door["connects"][0]))
    dx, dy = xy[0] - door["pose"][0], xy[1] - door["pose"][1]
    across = abs(dx * n[0] + dy * n[1])          # distance from the wall line
    along = abs(dx * n[1] - dy * n[0])           # distance along the wall from the door center
    return across < CROSS_DONE_M and along < DOORWAY_HALF_WIDTH_M


def switch_active(ws, switch_id):
    return any(s["id"] == switch_id and s.get("active") for s in (ws or {}).get("switches", []))


def door_open(ws, door_id):
    return any(d["id"] == door_id and d.get("open") for d in (ws or {}).get("doors", []))


def holder_must_stay(switch_id, robot_id, sc, ws, robot_xy, steady_holders):
    """(door id, robot id) if the robot holding switch_id must stay on it, else None.

    A holder stays while another robot is in the opening of a door that would close without
    this switch. Another switch only counts as keeping the door open if it is a latch that is
    on, or a hold switch that is on AND held by a robot that keeps holding it: its executor
    task is still HOLD:<that switch> with nothing pending (steady_holders: {switch: {robots}}).
    """
    modes = {s["id"]: s["mode"] for s in sc["switches"]}

    def keeps_open(s):
        if not switch_active(ws, s):
            return False
        if modes.get(s) == "latch":
            return True
        return bool(steady_holders.get(s, set()) - {robot_id})

    for door in sc["doors"]:
        if switch_id not in door["requires"]:
            continue
        others = [s for s in door["requires"] if s != switch_id]
        if door["logic"] == "any_of" and any(keeps_open(s) for s in others):
            continue                                # another switch keeps it open
        for rid, xy in robot_xy.items():
            if rid != robot_id and xy is not None and in_doorway(door, xy, sc):
                return door["id"], rid
    return None


def waiting_for(door_id, ws):
    """The tasks a robot waiting at a closed door is waiting for (from the world state)."""
    tasks = {t["id"]: t for t in (ws or {}).get("tasks", [])}
    cross = tasks.get(f"CROSS:{door_id}")
    if cross and cross.get("depends"):
        return list(cross["depends"])
    enablers = sorted(t["id"] for t in tasks.values() if t.get("enables") == f"CROSS:{door_id}")
    return enablers or None


def finish_seen(ws, robot_id):
    """True if the world state already shows the robot without a task."""
    return any(r.get("id") == robot_id and r.get("task") is None for r in (ws or {}).get("robots", []))


# ------------------------------------------------------- the executor (no ROS) --

class RobotRun:
    """What one robot is doing."""

    def __init__(self, rid, start_pose):
        self.rid = rid
        x, y, yaw = (list(start_pose) + [0.0, 0.0, 0.0])[:3]
        self.start = (x, y, yaw)            # map -> odom (see launch/navigation.launch.py)
        self.xy = None                      # position in the map frame, from odometry
        self.task = None                    # current task id, or None
        self.done_task = None               # last finished (or given-up) task
        self.pending = None                 # next task, deferred while the robot must keep holding
        self.status = "ok"                  # "ok" or "waiting"
        self.waiting_for = None
        self.cross = None                   # cross_plan() for a CROSS task
        self.exit_spot = None
        self.arrived = None                 # when the robot reached its switch pad
        # Nav2 goal bookkeeping
        self.goal_xy = None
        self.nav = None                     # None | "no_server" | "pending" | "active" | "succeeded" | "failed"
        self.gen = 0                        # increases with every goal or cancel; stale replies are ignored
        self.failures = 0                   # Nav2 failures in a row
        self.retry_at = 0.0


class Executor:
    """The executor's decisions, without ROS.

    nav: sends goals for it: nav.ready(rid) -> bool, nav.send(rid, xy, gen), nav.cancel(rid, gen).
         Replies come back through goal_accepted(rid, gen) and goal_done(rid, gen, ok, why).
    log(text): one line of log.   clock(): monotonic seconds.   on_event(dict): mission events.
    """

    def __init__(self, sc, nav, log, clock=time.monotonic, on_event=None):
        self.sc, self.nav, self.log, self.clock = sc, nav, log, clock
        self.on_event = on_event or (lambda event: None)
        self.radius = sc.get("scenario", {}).get("on_pad_radius_m", 0.30)
        self.switches = {s["id"]: s for s in sc["switches"]}
        self.doors = {d["id"]: d for d in sc["doors"]}
        self.exit_xy = (sc["exit"]["pose"][0], sc["exit"]["pose"][1])
        self.exit_room = room_by_id(sc, room_of(self.exit_xy, sc["rooms"]))
        self.robots = {r["id"]: RobotRun(r["id"], r.get("start_pose", [0.0, 0.0, 0.0])) for r in sc["robots"]}
        self.ws = None
        self.first_plan_at = None
        self.exit_times = {}
        self.mission_done = False

    # ---- inputs
    def set_pose(self, rid, xy):
        self.robots[rid].xy = xy

    def set_odom(self, rid, px, py):
        """Odometry position (odom frame) -> map frame, using the start pose."""
        x0, y0, yaw0 = self.robots[rid].start
        self.set_pose(rid, (x0 + math.cos(yaw0) * px - math.sin(yaw0) * py,
                            y0 + math.sin(yaw0) * px + math.cos(yaw0) * py))

    def set_world_state(self, ws):
        self.ws = ws

    def on_plan(self, plan):
        if not isinstance(plan, dict):
            self.log(f"ignoring a plan that is not a JSON object: {str(plan)[:80]}")
            return
        if self.first_plan_at is None:
            self.first_plan_at = self.clock()
            self.event({"event": "mission_started", "time": time.time(), "plan": plan})
        for rid, task in plan.items():
            if rid not in self.robots:
                self.log(f"plan names unknown robot {rid!r}; ignored")
                continue
            self.assign(self.robots[rid], task)

    # ---- tasks
    def steady_holders(self):
        """{switch: {robots}} whose task is HOLD:<switch> with nothing pending."""
        out = {}
        for o in self.robots.values():
            kind, target = parse_task(o.task)
            if kind == "HOLD" and o.pending is None:
                out.setdefault(target, set()).add(o.rid)
        return out

    def must_stay(self, r):
        """(door, robot) if r holds a switch that a robot in a doorway depends on, else None."""
        kind, target = parse_task(r.task)
        if kind != "HOLD" or not switch_active(self.ws, target):
            return None                             # not holding a switch that is on
        return holder_must_stay(target, r.rid, self.sc, self.ws,
                                {o.rid: o.xy for o in self.robots.values()}, self.steady_holders())

    def repeat_of_finished(self, r, task):
        """True if `task` is the robot's finished task sent again before it can mean a new request."""
        if r.task is not None or task != r.done_task:
            return False
        if not finish_seen(self.ws, r.rid):
            return True                             # the planner may not have seen it finish yet
        return task == "EXIT" and r.exit_spot is not None and r.xy is not None \
            and dist(r.xy, r.exit_spot) <= EXIT_STAY_M

    def assign(self, r, task):
        """Apply one robot's entry of a plan. Returns what happened (for tests)."""
        task = "WAIT" if task is None else task
        if task != r.task:
            blocker = self.must_stay(r)
            if blocker:                             # interlock: don't drop a gate onto a robot
                if r.pending != task:
                    self.log(f"{r.rid}: stays on {parse_task(r.task)[1]} until {blocker[1]} is "
                             f"through {blocker[0]}, then {task}")
                r.pending = task
                return "deferred"
        r.pending = None
        if task == "WAIT":
            if r.task is not None:                  # an idle robot keeps its last finished task
                self.log(f"{r.rid}: WAIT (stops {r.task})")
                r.done_task = None
            self.cancel(r)
            r.task, r.status, r.waiting_for = None, "ok", None
            return "wait"
        if task == r.task:
            return "kept"                           # same task again: keep going
        if self.repeat_of_finished(r, task):
            return "ignored"
        problem = check_task(task, self.sc)
        if problem:
            self.log(f"{r.rid}: cannot execute {task!r} ({problem}); keeps {r.task}")
            return "rejected"
        self.log(f"{r.rid}: new task {task}" + (f" (was {r.task})" if r.task else ""))
        self.cancel(r)                              # the old goal stops, whatever comes next
        r.task, r.done_task = task, None
        r.status, r.waiting_for, r.cross, r.exit_spot = "ok", None, None, None
        r.failures, r.retry_at, r.arrived = 0, 0.0, None
        return "started"

    def finish(self, r, note=""):
        self.log(f"{r.rid}: {r.task} done{note}")
        if r.task == "EXIT" and self.first_plan_at is not None:
            self.exit_times.setdefault(r.rid, round(self.clock() - self.first_plan_at, 2))
        r.done_task, r.task = r.task, None
        r.status, r.waiting_for, r.failures = "ok", None, 0
        self.check_mission()

    def give_up(self, r, why):
        self.log(f"{r.rid}: gives up {r.task}: {why}; the planner will replan")
        self.cancel(r)
        r.done_task, r.task = r.task, None
        r.status, r.waiting_for, r.failures = "ok", None, 0

    def check_mission(self):
        if self.mission_done or not all(o.task is None and o.done_task == "EXIT" for o in self.robots.values()):
            return
        self.mission_done = True
        self.log("all robots are at the exit")
        self.event({"event": "mission_complete", "time": time.time(),
                    "t_since_first_plan": round(self.clock() - self.first_plan_at, 2)
                    if self.first_plan_at is not None else None,
                    "exit_times": dict(sorted(self.exit_times.items()))})

    def event(self, event):
        self.log("mission: " + json.dumps(event))
        self.on_event(event)

    # ---- Nav2 goals
    def cancel(self, r):
        r.gen += 1
        self.nav.cancel(r.rid, r.gen)
        r.nav, r.goal_xy = None, None

    def go_to(self, r, xy):
        """Make sure the robot is driving to xy (sends a goal only when needed)."""
        if r.goal_xy == xy and r.nav in ("pending", "active", "succeeded"):
            return
        if r.goal_xy == xy and r.nav == "failed" and self.clock() < r.retry_at:
            return
        if not self.nav.ready(r.rid):
            if r.nav != "no_server":
                self.log(f"{r.rid}: waiting for Nav2 (/{r.rid}/navigate_to_pose)")
            r.nav, r.goal_xy = "no_server", None
            return
        if r.goal_xy != xy:
            r.failures = 0
        r.gen += 1
        r.goal_xy, r.nav = xy, "pending"
        self.nav.send(r.rid, xy, r.gen)

    def goal_accepted(self, rid, gen):
        r = self.robots[rid]
        if gen == r.gen:
            r.nav = "active"

    def goal_done(self, rid, gen, ok, why=""):
        r = self.robots[rid]
        if gen != r.gen:
            return                                  # an old goal (replaced or canceled)
        if ok:
            r.nav, r.failures = "succeeded", 0
            return
        r.failures += 1
        if r.failures >= MAX_NAV_FAILURES:
            self.give_up(r, f"Nav2 failed {r.failures} times in a row (last: {why})")
            return
        delay = 2.0 * r.failures
        r.nav, r.retry_at = "failed", self.clock() + delay
        self.log(f"{r.rid}: Nav2 goal {r.goal_xy} for {r.task} failed ({why}, {r.failures}x); "
                 f"retrying in {delay:.0f} s")

    # ---- one control step
    def step(self):
        for r in self.robots.values():
            if r.pending is not None and self.must_stay(r) is None:
                self.assign(r, r.pending)           # the doorway is clear: do the deferred task
        for r in self.robots.values():
            self.step_robot(r)

    def step_robot(self, r):
        if r.task is None or r.xy is None:
            return
        ws = self.ws
        kind, target = parse_task(r.task)
        if kind in ("ACTIVATE", "HOLD"):
            pad = (self.switches[target]["pose"][0], self.switches[target]["pose"][1])
            if kind == "ACTIVATE" and switch_active(ws, target):
                self.finish(r)
                return
            on_pad = dist(r.xy, pad) <= self.radius
            if on_pad and r.nav == "succeeded":
                if r.arrived is None:
                    r.arrived = self.clock()
                if kind == "ACTIVATE" and self.clock() - r.arrived > ACTIVATE_GIVE_UP_S:
                    self.finish(r, " (on the pad, but the switch did not turn on: wrong color?)")
                return
            r.arrived = None
            if not on_pad and r.nav == "succeeded":
                r.nav = None                        # pushed off the pad: drive back
            self.go_to(r, pad)
        elif kind == "CROSS":
            door = self.doors[target]
            if r.cross is None:
                r.cross = cross_plan(door, r.xy, self.sc)
            action = cross_action(door_open(ws, target), progress_past(door, r.cross, r.xy))
            reached_far_goal = r.nav == "succeeded" and r.goal_xy == r.cross["beyond"]
            if action == "done" or reached_far_goal:
                self.finish(r)
                return
            if action == "beyond":
                if r.status != "ok":
                    self.log(f"{r.rid}: {target} is open, crossing")
                r.status, r.waiting_for = "ok", None
                self.go_to(r, r.cross["beyond"])
            else:
                self.go_to(r, r.cross["staging"])
                at_door = dist(r.xy, r.cross["staging"]) <= REACHED_M or r.nav == "succeeded"
                if at_door and r.status != "waiting" and r.goal_xy == r.cross["staging"]:
                    r.status, r.waiting_for = "waiting", waiting_for(target, ws)
                    self.log(f"{r.rid}: waiting at closed {target} for {r.waiting_for}")
        elif kind == "EXIT":
            if r.exit_spot is None:
                taken = [o.exit_spot for o in self.robots.values() if o is not r and o.exit_spot]
                r.exit_spot = exit_slot(self.exit_xy, r.xy, taken, self.exit_room)
            if dist(r.xy, r.exit_spot) <= REACHED_M or (r.nav == "succeeded" and r.goal_xy == r.exit_spot):
                self.finish(r)
                return
            self.go_to(r, r.exit_spot)

    def status(self):
        """The /team/robot_status message."""
        return {rid: {"task": r.task,
                      "status": {"type": r.status, "repair_time": None, "waiting_for": r.waiting_for}}
                for rid, r in self.robots.items()}


# ------------------------------------------------------- self-test (no ROS) --

class FakeNav:
    """Stands in for Nav2 in the self-test: records goals and cancels."""

    def __init__(self):
        self.sent, self.canceled, self.server = [], [], True

    def ready(self, rid):
        return self.server

    def send(self, rid, xy, gen):
        self.sent.append((rid, xy, gen))

    def cancel(self, rid, gen):
        self.canceled.append(rid)


def selftest():
    from world_state import TEST_SCENARIO as sc
    door = sc["doors"][0]
    bad = 0

    def check(name, got, want):
        nonlocal bad
        ok = got == want
        numbers = lambda t: isinstance(t, tuple) and all(isinstance(v, (int, float)) for v in t)
        if numbers(got) and numbers(want) and len(got) == len(want):
            ok = all(abs(g - w) < 1e-6 for g, w in zip(got, want))   # points: allow rounding
        bad += not ok
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + ("" if ok else f"\n        got {got!r}, want {want!r}"))

    print("task ids:")
    check("HOLD:S1", parse_task("HOLD:S1"), ("HOLD", "S1"))
    check("EXIT", parse_task("EXIT"), ("EXIT", None))
    check("EXPLORE:1,2 is not a task", parse_task("EXPLORE:1,2"), (None, None))
    check("CROSS:D9 is not in the scenario", check_task("CROSS:D9", sc), "no door 'D9' in the scenario")

    print("Nav2 goals in the odometry frame (odometry drift after a bump):")
    check("no drift: the goal is unchanged", to_odometry_frame((2.0, 1.0), (0.5, 0.5, 0.3), (0.5, 0.5, 0.3)),
          (2.0, 1.0))
    check("odometry 0.5 m too far east: the goal moves 0.5 m east",
          to_odometry_frame((2.0, 1.0), (0.0, 0.0, 0.0), (0.5, 0.0, 0.0)), (2.5, 1.0))
    check("odometry heading 90 deg too far left: a goal 1 m east is 1 m north",
          to_odometry_frame((1.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2)), (0.0, 1.0))
    check("CROSS:D1 is fine", check_task("CROSS:D1", sc), None)

    print("crossing D1 (wall at x = 0 between 1,1 and 1,2):")
    west = cross_plan(door, (-4.8, 0.65), sc)
    check("from 1,1: far room is 1,2", (west["near"], west["far"]), ("1,1", "1,2"))
    check("from 1,1: goal beyond the door", west["beyond"], (0.9, 0.0))
    check("from 1,1: waiting spot in front of the door", west["staging"], (-0.9, 0.0))
    east = cross_plan(door, (4.0, 1.0), sc)
    check("from 1,2: far room is 1,1 (crossing back)", (east["near"], east["far"]), ("1,2", "1,1"))
    check("from 1,2: goal beyond the door", east["beyond"], (-0.9, 0.0))
    check("progress of a robot 0.7 m into 1,2", round(progress_past(door, west, (0.7, 0.3)), 6), 0.7)

    print("crossing rules:")
    check("door closed, robot far away -> wait in front", cross_action(False, -3.0), "staging")
    check("door open -> drive through", cross_action(True, -3.0), "beyond")
    check("door closes while robot is in the doorway -> keep going", cross_action(False, -0.1), "beyond")
    check("0.6 m past the door -> done", cross_action(False, 0.6), "done")
    ws = {"tasks": [{"id": "CROSS:D1", "depends": ["HOLD:S1"], "enables": None},
                    {"id": "HOLD:S1", "depends": None, "enables": "CROSS:D1"}]}
    check("waiting for the door's HOLD tasks", waiting_for("D1", ws), ["HOLD:S1"])
    ws_latch = {"tasks": [{"id": "CROSS:D1", "depends": None, "enables": None},
                          {"id": "ACTIVATE:S4", "depends": None, "enables": "CROSS:D1"}]}
    check("latch door: waiting for ACTIVATE", waiting_for("D1", ws_latch), ["ACTIVATE:S4"])

    print("holder interlock (D1 any_of S1, S2):")
    s2_only = {"switches": [{"id": "S1", "active": False}, {"id": "S2", "active": True}]}
    both = {"switches": [{"id": "S1", "active": True}, {"id": "S2", "active": True}]}
    check("robot1 in the doorway, only S2 on: robot2 stays on S2",
          holder_must_stay("S2", "robot2", sc, s2_only, {"robot1": (0.3, 0.0), "robot2": (1.1, 1.45)},
                           {"S2": {"robot2"}}), ("D1", "robot1"))
    check("robot1 clear of the doorway: robot2 may leave",
          holder_must_stay("S2", "robot2", sc, s2_only, {"robot1": (0.9, 0.0), "robot2": (1.1, 1.45)},
                           {"S2": {"robot2"}}), None)
    check("S1 on and steadily held by robot3: robot2 may leave",
          holder_must_stay("S2", "robot2", sc, both, {"robot1": (0.3, 0.0), "robot2": (1.1, 1.45)},
                           {"S1": {"robot3"}, "S2": {"robot2"}}), None)
    check("S1 on, but its holder is leaving too: robot2 stays",
          holder_must_stay("S2", "robot2", sc, both, {"robot1": (0.3, 0.0), "robot2": (1.1, 1.45)},
                           {"S2": {"robot2"}}), ("D1", "robot1"))

    print("exit spots:")
    exit_xy, room = (5.1, 0.0), sc["rooms"][1]
    first = exit_slot(exit_xy, (0.9, 0.0), [], room)
    check("first robot parks on its own side of the exit", first, (4.5, 0.0))
    second = exit_slot(exit_xy, (1.1, 1.45), [first], room)
    check("second robot keeps its distance", dist(second, first) >= EXIT_SLOT_SPACING_M, True)
    check("second robot stays inside the room", second == clamp_into(room, second, margin=0.35), True)

    # ---- the Executor class with a fake Nav2
    def world(tasks=None, on=(), opened=False):
        """A minimal world state: robots' tasks, switches that are on, door D1 open or not."""
        return {"robots": [{"id": rid, "task": t} for rid, t in (tasks or {}).items()],
                "switches": [{"id": s, "active": s in on} for s in ("S1", "S2")],
                "doors": [{"id": "D1", "open": opened}], "tasks": []}

    def executor(scenario=sc, clock=None):
        nav, lines = FakeNav(), []
        return Executor(scenario, nav, lines.append, clock=clock or (lambda: 0.0)), nav, lines

    print("re-sent finished task (cross back):")
    ex, nav, _ = executor()
    r2 = ex.robots["robot2"]
    ex.set_pose("robot2", (-0.9, 0.0))
    ex.set_world_state(world({"robot2": None}, on=("S1",), opened=True))
    ex.on_plan({"robot2": "CROSS:D1"})
    ex.step()
    check("CROSS:D1 starts: goal beyond the door", nav.sent[-1][:2], ("robot2", (0.9, 0.0)))
    ex.set_pose("robot2", (0.7, 0.0))
    ex.step()
    check("0.7 m past the door: done", (r2.task, r2.done_task), (None, "CROSS:D1"))
    ex.set_world_state(world({"robot2": "CROSS:D1"}, on=("S1",), opened=True))
    check("re-sent while the world state still shows CROSS:D1: ignored",
          ex.assign(r2, "CROSS:D1"), "ignored")
    ex.set_world_state(world({"robot2": None}, on=("S1",), opened=True))
    check("re-sent after the world state shows it finished: crosses back",
          ex.assign(r2, "CROSS:D1"), "started")
    ex.step()
    check("crossing back: goal beyond the door in 1,1", nav.sent[-1][:2], ("robot2", (-0.9, 0.0)))

    print("ACTIVATE that gives up (latch S1 that stays off):")
    t = [0.0]
    latch_sc = {**sc, "switches": [dict(sc["switches"][0], mode="latch"), sc["switches"][1]]}
    ex, nav, _ = executor(latch_sc, clock=lambda: t[0])
    r1 = ex.robots["robot1"]
    ex.set_pose("robot1", (-1.1, -1.45))
    ex.set_world_state(world({"robot1": None}))
    ex.on_plan({"robot1": "ACTIVATE:S1"})
    ex.step()
    ex.goal_done("robot1", nav.sent[-1][2], True)
    ex.step()
    t[0] = 6.0
    ex.step()
    check("gives up after 5 s on the pad", (r1.task, r1.done_task), (None, "ACTIVATE:S1"))
    ex.set_world_state(world({"robot1": "ACTIVATE:S1"}))
    check("re-sent before the world state shows it: ignored", ex.assign(r1, "ACTIVATE:S1"), "ignored")
    ex.set_world_state(world({"robot1": None}))
    check("re-sent after: tried again", ex.assign(r1, "ACTIVATE:S1"), "started")

    print("EXIT is idempotent:")
    ex, nav, _ = executor()
    r1 = ex.robots["robot1"]
    ex.set_pose("robot1", (4.5, 0.0))
    ex.set_world_state(world({"robot1": None}))
    ex.on_plan({"robot1": "EXIT"})
    ex.step()
    check("already at its spot: EXIT done at once", (r1.task, r1.done_task), (None, "EXIT"))
    check("EXIT re-sent while parked (world state shows it finished): ignored",
          ex.assign(r1, "EXIT"), "ignored")

    print("Nav2 failures:")
    t = [0.0]
    ex, nav, lines = executor(clock=lambda: t[0])
    r1 = ex.robots["robot1"]
    ex.set_pose("robot1", (-4.8, -0.65))
    ex.set_world_state(world({"robot1": None}))
    ex.on_plan({"robot1": "EXIT"})
    for attempt in range(MAX_NAV_FAILURES):
        ex.step()
        ex.goal_done("robot1", nav.sent[-1][2], False, "aborted")
        t[0] += 10.0
    check(f"{MAX_NAV_FAILURES} goals sent", len(nav.sent), MAX_NAV_FAILURES)
    check(f"after {MAX_NAV_FAILURES} failures in a row: task given up (null), status ok",
          (r1.task, r1.done_task, r1.status), (None, "EXIT", "ok"))
    check("the give-up is logged", any("gives up EXIT" in line for line in lines), True)

    print("a new task cancels the old goal:")
    ex, nav, _ = executor()
    ex.set_pose("robot1", (-4.8, -0.65))
    ex.set_world_state(world({"robot1": None}))
    ex.on_plan({"robot1": "HOLD:S1"})
    ex.step()
    nav.canceled.clear()
    ex.on_plan({"robot1": "EXIT"})
    check("HOLD -> EXIT: the HOLD goal is canceled at once", nav.canceled, ["robot1"])

    print("interlock with three robots (robot3 in the doorway, both holders told to leave):")
    sc3 = {**sc, "robots": sc["robots"] + [{"id": "robot3", "colors": ["green"], "start_pose": [-3.0, 0.0, 0.0]}]}
    ex, nav, lines = executor(sc3)
    for rid, xy in (("robot1", (-1.1, -1.45)), ("robot2", (1.1, 1.45)), ("robot3", (0.1, 0.0))):
        ex.set_pose(rid, xy)
    ex.set_world_state(world({"robot1": None, "robot2": None, "robot3": None}, on=("S1", "S2"), opened=True))
    ex.on_plan({"robot1": "HOLD:S1", "robot2": "HOLD:S2", "robot3": "CROSS:D1"})
    ex.on_plan({"robot1": "EXIT", "robot2": "EXIT", "robot3": "CROSS:D1"})
    tasks = {rid: (r.task, r.pending) for rid, r in ex.robots.items()}
    check("robot1 leaves S1 (robot2 still holds S2)", tasks["robot1"], ("EXIT", None))
    check("robot2 stays on S2 until robot3 is through", tasks["robot2"], ("HOLD:S2", "EXIT"))
    ex.set_pose("robot3", (0.9, 0.0))
    ex.step()
    check("robot3 through: robot2 leaves too", ex.robots["robot2"].task, "EXIT")

    print("mission events:")
    events = []
    ex = Executor(sc, FakeNav(), lambda text: None, clock=lambda: 7.0, on_event=events.append)
    ex.set_world_state(world({"robot1": None, "robot2": None}))
    for rid, xy in (("robot1", (4.5, 0.0)), ("robot2", (5.1, 0.6))):
        ex.set_pose(rid, xy)
    ex.on_plan({"robot1": "EXIT", "robot2": "EXIT"})
    ex.robots["robot2"].exit_spot = (5.1, 0.6)
    ex.step()
    check("events: mission_started, mission_complete", [e["event"] for e in events],
          ["mission_started", "mission_complete"])
    check("exit times per robot", events[-1]["exit_times"], {"robot1": 0.0, "robot2": 0.0})

    print("ALL PASS" if bad == 0 else f"{bad} FAILED")
    return bad == 0


# --------------------------------------------------------------- ROS 2 node --

def run(scenario_path):
    import rclpy
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from std_msgs.msg import String

    with open(scenario_path) as f:
        sc = yaml.safe_load(f)

    rclpy.init()
    node = rclpy.create_node("executor")
    t0 = time.monotonic()
    log = lambda text: print(f"[{time.monotonic() - t0:7.2f}s] {text}", flush=True)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    truth, odom = {}, {}         # robot id -> (x, y, yaw) in the map frame: true (Gazebo), and by odometry

    class Nav2Goals:
        """Sends the executor's goals to /<robot>/navigate_to_pose and reports back.

        A goal is given in true world coordinates and sent shifted into the robot's odometry frame
        (to_odometry_frame). While it is active, it is re-sent when the robot's drift changes by
        REGOAL_M, and reported as failed when the robot is stuck (truly not moving for STUCK_S, e.g.
        wedged against a wall with its wheels slipping). Every send has its own token, so the
        result of a goal that was replaced by a re-send is ignored.
        """

        def __init__(self):
            self.ex = None
            self.clients = {r["id"]: ActionClient(node, NavigateToPose, f"/{r['id']}/navigate_to_pose")
                            for r in sc["robots"]}
            self.latest = {rid: 0 for rid in self.clients}
            self.token = {rid: 0 for rid in self.clients}
            self.handles = {}
            self.target = {}             # rid -> (goal in world coordinates, gen) while a goal is out
            self.sent = {}               # rid -> the goal as sent (odometry frame)
            self.still = {}              # rid -> (true xy, time) when it last moved STUCK_M
            self.drift_logged = {rid: 0.0 for rid in self.clients}

        def ready(self, rid):
            return self.clients[rid].server_is_ready()

        def goal_for(self, rid, xy):
            if rid in truth and rid in odom:
                return to_odometry_frame(xy, truth[rid], odom[rid])
            return tuple(xy)

        def send(self, rid, xy, gen):
            self.latest[rid] = gen
            self.target[rid] = (tuple(xy), gen)
            self.still.pop(rid, None)
            self._send(rid)

        def _send(self, rid):
            xy, gen = self.target[rid]
            gx, gy = self.goal_for(rid, xy)
            self.token[rid] += 1
            token = self.token[rid]
            self.sent[rid] = (gx, gy)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"       # stamp 0 = use the latest transform
            goal.pose.pose.position.x, goal.pose.pose.position.y = float(gx), float(gy)
            goal.pose.pose.orientation.w = 1.0
            self.clients[rid].send_goal_async(goal).add_done_callback(
                lambda f: self._response(rid, gen, token, f))

        def cancel(self, rid, gen):
            self.latest[rid] = gen
            self.token[rid] += 1
            self.target.pop(rid, None)
            handle = self.handles.pop(rid, None)
            if handle is not None:
                handle.cancel_goal_async()

        def refresh(self):
            """Each step: re-send goals that drift moved, and fail goals of stuck robots."""
            now = time.monotonic()
            for rid in self.clients:
                if rid in truth and rid in odom:
                    off = dist(truth[rid], odom[rid])
                    if off > self.drift_logged[rid] + 0.25:
                        turn = math.degrees(math.remainder(odom[rid][2] - truth[rid][2], 2 * math.pi))
                        log(f"{rid}: odometry is off by {off:.2f} m and {turn:.0f} deg (a bump or wheel "
                            f"slip); its Nav2 goals are corrected")
                        self.drift_logged[rid] = off
            for rid, (xy, gen) in list(self.target.items()):
                if rid not in self.handles or rid not in truth:
                    continue                        # not accepted yet
                here = truth[rid][:2]
                last = self.still.get(rid)
                if last is None or dist(here, last[0]) > STUCK_M:
                    self.still[rid] = (here, now)
                elif now - last[1] > STUCK_S:
                    self.cancel(rid, gen)
                    self.ex.goal_done(rid, gen, False, f"stuck: moved less than {STUCK_M} m in {STUCK_S:.0f} s")
                    continue
                if dist(self.goal_for(rid, xy), self.sent[rid]) > REGOAL_M:
                    self._send(rid)

        def _response(self, rid, gen, token, future):
            handle = future.result()
            if token != self.token[rid]:
                if handle.accepted:
                    handle.cancel_goal_async()      # a newer goal, a re-send or a cancel replaced this one
                return
            if not handle.accepted:
                self.target.pop(rid, None)
                self.ex.goal_done(rid, gen, False, "goal rejected")
                return
            self.handles[rid] = handle
            self.ex.goal_accepted(rid, gen)
            handle.get_result_async().add_done_callback(lambda f: self._result(rid, gen, token, f))

        def _result(self, rid, gen, token, future):
            if token != self.token[rid]:
                return                              # replaced by a re-send (Nav2 aborts the old goal)
            self.target.pop(rid, None)
            self.handles.pop(rid, None)
            status = future.result().status
            why = {GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled"}.get(
                status, f"status {status}")
            self.ex.goal_done(rid, gen, status == GoalStatus.STATUS_SUCCEEDED, why)

    mission_pub = node.create_publisher(String, MISSION_TOPIC,
                                        QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    nav = Nav2Goals()
    ex = Executor(sc, nav, log, on_event=lambda e: mission_pub.publish(String(data=json.dumps(e))))
    nav.ex = ex

    status_pub = node.create_publisher(String, ROBOT_STATUS_TOPIC, latched)
    last_status = {"text": None, "time": -math.inf}

    def publish_status():
        text = json.dumps(ex.status())
        now = time.monotonic()
        if text != last_status["text"] or now - last_status["time"] >= STATUS_PERIOD_S:
            status_pub.publish(String(data=text))
            last_status.update(text=text, time=now)

    def yaw_of(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def on_odom(rid, m):
        x0, y0, yaw0 = ex.robots[rid].start          # map -> odom = the start pose
        px, py = m.pose.pose.position.x, m.pose.pose.position.y
        odom[rid] = (x0 + math.cos(yaw0) * px - math.sin(yaw0) * py,
                     y0 + math.sin(yaw0) * px + math.cos(yaw0) * py, yaw0 + yaw_of(m.pose.pose.orientation))
        if rid not in truth:
            ex.set_pose(rid, odom[rid][:2])          # no Gazebo poses (yet): odometry only

    for rid in ex.robots:
        node.create_subscription(Odometry, f"/{rid}/odom", lambda m, rid=rid: on_odom(rid, m),
                                 qos_profile_sensor_data)

    # True poses from Gazebo, as the switch manager reads them (Gazebo's transport, not ROS).
    try:
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
    except ImportError:
        GzNode = None
        log("Gazebo Python bindings not found: positions from odometry only (no drift correction)")
    if GzNode is not None:
        def on_gz_poses(msg):
            for pose in msg.pose:
                if pose.name in ex.robots:           # model name == robot id
                    truth[pose.name] = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
                    ex.set_pose(pose.name, truth[pose.name][:2])
        gz_node = GzNode()
        gz_world = sc.get("scenario", {}).get("gz_world_name", "escape_maze")
        gz_node.subscribe(Pose_V, f"/world/{gz_world}/pose/info", on_gz_poses)

    def on_world_state(msg):
        try:
            ex.set_world_state(json.loads(msg.data))
        except json.JSONDecodeError as e:
            log(f"ignoring a world state that is not JSON: {e}")

    def on_plan(msg):
        try:
            plan = json.loads(msg.data)
        except json.JSONDecodeError as e:
            log(f"ignoring a plan that is not JSON: {e}")
            return
        ex.on_plan(plan)
        publish_status()

    def on_step():
        ex.step()
        nav.refresh()
        publish_status()

    node.create_subscription(String, WORLD_STATE_TOPIC, on_world_state, latched)
    node.create_subscription(String, PLAN_TOPIC, on_plan, 10)   # planners publish volatile
    node.create_timer(1.0 / STEP_HZ, on_step)
    publish_status()
    log(f"executor up; robots {list(ex.robots)}; listening on {PLAN_TOPIC}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for r in ex.robots.values():
            ex.cancel(r)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) == 2 and sys.argv[1] == "--selftest":
        sys.exit(0 if selftest() else 1)
    if len(sys.argv) == 2:
        run(sys.argv[1])
        sys.exit(0)
    sys.exit(__doc__)
