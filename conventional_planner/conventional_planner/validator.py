"""Validate conventional planner assignments against the current world state."""
from collections import Counter

from conventional_planner.conventional_planner import (
    _costs_by_robot,
    _synthesize_tasks,
)

ALWAYS_ALLOWED = {'WAIT'}
SHAREABLE = {'EXIT', 'WAIT'}
SWITCH_TASKS = {'ACTIVATE', 'HOLD'}


def validate_plan(plan, state):
    """Return human-readable assignment violations; an empty list means valid."""
    if not isinstance(plan, dict):
        return ['plan must be a mapping of robot ids to task ids']

    robots = {
        robot['id']: robot
        for robot in state.get('robots', [])
        if isinstance(robot, dict) and 'id' in robot
    }
    _, available_tasks = _synthesize_tasks(state)
    tasks = {
        task['id']: task
        for task in available_tasks
        if isinstance(task, dict) and 'id' in task
    }
    switches = {
        switch['id']: switch
        for switch in state.get('switches', [])
        if isinstance(switch, dict) and 'id' in switch
    }
    doors = {
        door['id']: door
        for door in state.get('doors', [])
        if isinstance(door, dict) and 'id' in door
    }
    costs = _costs_by_robot(state.get('costs', {}))
    errors = []

    for robot_id in plan:
        if robot_id not in robots:
            errors.append(f'unknown robot id {robot_id!r}')
    for robot_id in robots:
        if robot_id not in plan:
            errors.append(f'{robot_id} has no task (use "WAIT" for an idle robot)')

    for robot_id, task_id in plan.items():
        if robot_id not in robots or task_id in ALWAYS_ALLOWED:
            continue
        task = tasks.get(task_id)
        if task is None:
            errors.append(f'{robot_id}: unknown task id {task_id!r}')
            continue
        color = task.get('needs_color')
        if (task.get('type') in SWITCH_TASKS and color
                and color not in robots[robot_id].get('colors', [])):
            errors.append(
                f'{robot_id}: {task_id} needs a {color} robot, '
                f'{robot_id} is {robots[robot_id].get("colors")}')
        if task_id not in costs.get(robot_id, {}):
            errors.append(f'{robot_id}: {task_id} is unreachable for {robot_id} (no cost entry)')

    for task_id, count in Counter(plan.values()).items():
        if count > 1 and task_id not in SHAREABLE:
            errors.append(
                f'{task_id} is assigned to {count} robots; only EXIT and WAIT may be shared')

    latched = {
        switch_id for switch_id, switch in switches.items()
        if switch.get('mode') == 'latch' and switch.get('active')
    }
    pressed = {
        task['target']
        for robot_id, task_id in plan.items()
        if robot_id in robots
        and task_id in tasks
        and (task := tasks[task_id]).get('type') in SWITCH_TASKS
        and (not task.get('needs_color')
             or task['needs_color'] in robots[robot_id].get('colors', []))
    }
    for robot_id, task_id in plan.items():
        task = tasks.get(task_id)
        if not task or task.get('type') != 'CROSS':
            continue
        door = doors.get(task.get('target'))
        if door is None:
            errors.append(f'{robot_id}: {task_id} refers to unknown door {task.get("target")!r}')
        elif not _door_stays_open(door, latched | pressed):
            errors.append(
                f'{robot_id}: {task_id} but door {door["id"]} is closed (or will close) '
                'and no robot is assigned to hold or activate a switch that opens it')
    return errors


def _door_stays_open(door, switches_on):
    rule = door.get('open_if')
    if not rule:
        return bool(door.get('open'))
    if 'all_of' in rule:
        return all(switch_id in switches_on for switch_id in rule['all_of'])
    return any(switch_id in switches_on for switch_id in rule.get('any_of', []))