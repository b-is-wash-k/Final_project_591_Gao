import json
import math

EXPLORE_COST_BONUS = 10
CHANGE_TASK_COST = 5


def _robot_status_type(robot):
    """Return the documented status type, accepting a legacy string for compatibility."""
    status = robot.get("status")
    if isinstance(status, dict):
        status_type = status.get("type")
        return status_type if isinstance(status_type, str) else "ok"
    if isinstance(status, str):
        return status
    return "ok"


def _costs_by_robot(raw_costs):
    """Normalize the documented list-wrapped costs and a direct mapping."""
    if isinstance(raw_costs, dict):
        return raw_costs
    if isinstance(raw_costs, list):
        merged = {}
        for entry in raw_costs:
            if isinstance(entry, dict):
                merged.update(entry)
        return merged
    return {}


def _task_cost(costs, robot_id, task_id):
    value = costs.get(robot_id, {}).get(task_id)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _can_do(robot, task):
    required_color = task.get("needs_color")
    return required_color is None or required_color in robot.get("colors", [])


def _synthesize_tasks(data):
    active_tasks = [task for task in data.get("tasks", [])
                    if isinstance(task, dict) and "id" in task]
    tasks = list(active_tasks)
    task_ids = {task["id"] for task in tasks}

    def add_task(task):
        if task["id"] not in task_ids:
            tasks.append(task)
            task_ids.add(task["id"])

    rooms = data.get("rooms", [])
    switches = {switch["id"]: switch for switch in data.get("switches", [])
                if isinstance(switch, dict) and "id" in switch}
    doors = {door["id"]: door for door in data.get("doors", [])
             if isinstance(door, dict) and "id" in door}

    for room in rooms:
        if room.get("exit"):
            exit_room_id = room.get("id")
            add_task({"id": "EXIT", "type": "EXIT",
                      "target": exit_room_id if exit_room_id is not None else "UNKNOWN",
                      "needs_color": None, "enables": None, "depends": None})

    door_locations = {}
    for room in rooms:
        for room_door in room.get("doors", []):
            door_id = room_door.get("id")
            if door_id is not None:
                door_locations.setdefault(door_id, []).append(room_door)

    for door_id, door in doors.items():
        requirements = door.get("open_if") or {}
        logic, required_switches = next(iter(requirements.items()), (None, []))
        required_switches = [switch_id for switch_id in required_switches
                             if switch_id in switches]
        inactive = [switch_id for switch_id in required_switches
                    if not switches[switch_id].get("active", False)]
        switch_tasks = []

        if not door.get("open", False):
            if logic == "all_of":
                needed_switches = inactive
            elif logic == "any_of" and not any(
                    switches[switch_id].get("active", False)
                    for switch_id in required_switches):
                needed_switches = inactive[:1]
            else:
                needed_switches = []

            for switch_id in needed_switches:
                switch = switches[switch_id]
                task_type = "HOLD" if switch.get("mode") == "hold" else "ACTIVATE"
                task_id = f"{task_type}:{switch_id}"
                switch_tasks.append(task_id)
                add_task({"id": task_id, "type": task_type, "target": switch_id,
                          "needs_color": switch.get("color"), "enables": f"CROSS:{door_id}",
                          "depends": None})

        at_unknown_frontier = any(location.get("other_room") == "UNKNOWN"
                                  for location in door_locations.get(door_id, []))
        if switch_tasks or (door.get("open", False) and at_unknown_frontier):
            add_task({"id": f"CROSS:{door_id}", "type": "CROSS", "target": door_id,
                      "needs_color": None, "enables": None,
                      "depends": switch_tasks or None})

    return active_tasks, tasks


def _switch_ids(door):
    """Switch ids in a door's open_if (empty while it is null)."""
    rule = door.get("open_if") or {}
    return [switch_id for ids in rule.values() for switch_id in ids]


def assign_tasks(input: str) -> str:
    """
    Assign a task to every robot according to proposal section 3.3.

    Args:
        input: JSON world state following planner_json_defs.txt.

    Returns:
        A JSON object mapping every robot id to its assigned task id.
    """
    data = json.loads(input)
    robots = data.get("robots", [])
    active_tasks, tasks = _synthesize_tasks(data)
    active_task_by_id = {task["id"]: task for task in active_tasks}
    costs = _costs_by_robot(data.get("costs", {}))
    output = {robot["id"]: "WAIT" for robot in robots if "id" in robot}
    operational = [robot for robot in robots if _robot_status_type(robot) == "ok"]

    doors = {door["id"]: door for door in data.get("doors", [])
             if isinstance(door, dict) and "id" in door}
    switches = {switch["id"]: switch for switch in data.get("switches", [])
                if isinstance(switch, dict) and "id" in switch}

    def has_exit(robot):
        return _task_cost(costs, robot["id"], "EXIT") is not None

    robot_room = {robot_id: room.get("id") for room in data.get("rooms", [])
                  for robot_id in room.get("robots", [])}
    switch_room = {switch_id: room.get("id") for room in data.get("rooms", [])
                   for switch_id in room.get("switches", [])}

    def same_side(robot, hold_task):
        """True if the robot is in the room of the switch to hold: the holder opens the door for
        the robots on its own side. A robot on the far side would only cross back."""
        return robot_room.get(robot["id"]) == switch_room.get(hold_task.get("target"))

    def needs_door(door_id, robots):
        """Some robot still has to get through door_id: it is crossing it now, or it
        cannot reach the exit yet but can reach the door."""
        cross_id = f"CROSS:{door_id}"
        return any(robot.get("task") == cross_id
                   or (not has_exit(robot) and _task_cost(costs, robot["id"], cross_id) is not None)
                   for robot in robots)

    assigned_tasks = set()
    for robot in operational:
        current = robot.get("task")
        task = active_task_by_id.get(current)
        if not task or task.get("type") not in {"HOLD", "CROSS"}:
            continue
        if task["type"] == "HOLD":
            others = [other for other in operational if other is not robot]
            if not any(needs_door(door_id, others) for door_id, door in doors.items()
                       if task["target"] in _switch_ids(door)):
                continue
        output[robot["id"]] = current
        assigned_tasks.add(current)

    # 3. Handoff: a robot that cannot reach the exit yet (for example the one holding the door
    # open for the others) gets through when a free robot takes over another switch of that
    # door (any_of). The executor makes it wait at the door until that switch is on.
    if "EXIT" in active_task_by_id:
        for robot in operational:
            if has_exit(robot) or output[robot["id"]].startswith("CROSS:"):
                continue
            best = None
            for door_id, door in doors.items():
                cross_id = f"CROSS:{door_id}"
                cross_cost = _task_cost(costs, robot["id"], cross_id)
                rule = door.get("open_if") or {}
                if cross_cost is None or "any_of" not in rule or cross_id in assigned_tasks:
                    continue
                for switch_id in rule["any_of"]:
                    switch = switches.get(switch_id, {})
                    task_id = ("HOLD:" if switch.get("mode") == "hold" else "ACTIVATE:") + switch_id
                    if task_id not in active_task_by_id or task_id == output[robot["id"]]:
                        continue
                    for helper in operational:
                        if helper is robot or output[helper["id"]] != "WAIT":
                            continue
                        help_cost = _task_cost(costs, helper["id"], task_id)
                        if help_cost is None or not _can_do(helper, active_task_by_id[task_id]):
                            continue
                        option = (cross_cost + help_cost, robot["id"], helper["id"], cross_id, task_id)
                        best = option if best is None else min(best, option)
            if best is not None:
                _, robot_id, helper_id, cross_id, task_id = best
                assigned_tasks.discard(output[robot_id])
                output[robot_id], output[helper_id] = cross_id, task_id
                assigned_tasks.update({cross_id, task_id})

    if operational and not assigned_tasks and all(_task_cost(costs, robot["id"], "EXIT") is not None
                           for robot in operational):
        for robot in operational:
            output[robot["id"]] = "EXIT"
        return json.dumps(output)

    remaining = [robot for robot in operational if output[robot["id"]] == "WAIT"]
    frontier = {door.get("id") for room in data.get("rooms", [])
                for door in room.get("doors", []) if door.get("other_room") == "UNKNOWN"}
    # Explore through a door into an UNKNOWN room once it stays open without a holder (no switch,
    # or latches keep it open): the world state then lists no "depends" for its CROSS task.
    cross_depends = {task.get("id"): task.get("depends") for task in tasks if isinstance(task, dict)}
    explore_ids = {f"CROSS:{door_id}" for door_id in frontier
                   if doors.get(door_id, {}).get("open") and not cross_depends.get(f"CROSS:{door_id}")}
    candidates = [
        task for task in tasks
        if isinstance(task, dict)
        and (task.get("type") == "ACTIVATE" or task.get("id") in explore_ids)
        and task.get("id") not in assigned_tasks
    ]

    edges = []
    for robot_index, robot in enumerate(remaining):
        robot_id = robot["id"]
        for task_index, task in enumerate(candidates):
            if not _can_do(robot, task):
                continue
            task_id = task["id"]
            path_cost = _task_cost(costs, robot_id, task_id)
            if path_cost is None:
                continue
            adjusted_cost = path_cost
            if task_id in explore_ids:
                adjusted_cost -= EXPLORE_COST_BONUS
            current = robot.get("task")
            if current is not None and current != task_id:
                adjusted_cost += CHANGE_TASK_COST
            edges.append((adjusted_cost, robot_index, task_index, robot_id, task_id))

    used_robots = set()
    used_tasks = set(assigned_tasks)
    for _, _, _, robot_id, task_id in sorted(edges):
        if robot_id in used_robots or task_id in used_tasks:
            continue
        output[robot_id] = task_id
        used_robots.add(robot_id)
        used_tasks.add(task_id)

    cross_tasks = {
        task["id"]: task for task in tasks
        if isinstance(task, dict) and task.get("type") == "CROSS" and "id" in task
    }
    hold_tasks = [
        task for task in tasks
        if isinstance(task, dict) and task.get("type") == "HOLD" and "id" in task
    ]

    def priority(task):
        value = task.get("priority", 0)
        return value if isinstance(value, (int, float)) and not isinstance(value, bool) else 0

    hold_tasks.sort(key=lambda task: (-priority(task), tasks.index(task)))
    for hold_task in hold_tasks:
        hold_id = hold_task["id"]
        cross_id = hold_task.get("enables")
        if cross_id not in cross_tasks:
            cross_id = next((task["id"] for task in cross_tasks.values()
                             if hold_id in (task.get("depends") or [])), None)
        if cross_id is None:
            continue

        holder = next((robot for robot in operational
                       if output[robot["id"]] == hold_id), None)
        crosser = next((robot for robot in operational
                        if output[robot["id"]] == cross_id), None)
        available = [robot for robot in operational if output[robot["id"]] == "WAIT"]

        if holder is not None and crosser is not None:
            break
        if holder is not None:
            choices = [(_task_cost(costs, robot["id"], cross_id), index, robot)
                       for index, robot in enumerate(available) if not has_exit(robot) and same_side(robot, hold_task)]
            choices = [choice for choice in choices if choice[0] is not None]
            if choices:
                _, _, robot = min(choices)
                output[robot["id"]] = cross_id
                break
        elif crosser is not None:
            choices = [(_task_cost(costs, robot["id"], hold_id), index, robot)
                       for index, robot in enumerate(available) if _can_do(robot, hold_task)]
            choices = [choice for choice in choices if choice[0] is not None]
            if choices:
                _, _, robot = min(choices)
                output[robot["id"]] = hold_id
                break
        elif len(available) >= 2:
            pairs = []
            for holder_index, candidate_holder in enumerate(available):
                if not _can_do(candidate_holder, hold_task):
                    continue
                hold_cost = _task_cost(costs, candidate_holder["id"], hold_id)
                if hold_cost is None:
                    continue
                for crosser_index, candidate_crosser in enumerate(available):
                    if holder_index == crosser_index or has_exit(candidate_crosser) \
                            or not same_side(candidate_crosser, hold_task):
                        continue
                    cross_cost = _task_cost(costs, candidate_crosser["id"], cross_id)
                    if cross_cost is not None:
                        pairs.append((hold_cost + cross_cost, holder_index,
                                      crosser_index, candidate_holder, candidate_crosser))
            if pairs:
                _, _, _, candidate_holder, candidate_crosser = min(pairs)
                output[candidate_holder["id"]] = hold_id
                output[candidate_crosser["id"]] = cross_id
                break

    return json.dumps(output)