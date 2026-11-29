import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from conventional_planner.conventional_planner import assign_tasks
from .validator import validate_plan


def replan_triggers(previous, current):
    """Return reasons to replan between consecutive world states."""
    if previous is None:
        return ['initial world state']

    def by_id(state, key):
        return {
            item['id']: item
            for item in state.get(key, [])
            if isinstance(item, dict) and 'id' in item
        }

    triggers = []
    for key, noun in (
        ('rooms', 'room'),
        ('switches', 'switch'),
        ('doors', 'door'),
        ('tasks', 'task'),
    ):
        old, new = by_id(previous, key), by_id(current, key)
        triggers.extend(f'found {noun} {item_id}' for item_id in sorted(new.keys() - old.keys()))
        triggers.extend(f'{noun} {item_id} removed'
                        for item_id in sorted(old.keys() - new.keys()))

    for key, noun, flag in (('switches', 'switch', 'active'), ('doors', 'door', 'open')):
        old = by_id(previous, key)
        for item_id, item in by_id(current, key).items():
            if item_id in old and bool(old[item_id].get(flag)) != bool(item.get(flag)):
                triggers.append(f'{noun} {item_id} {flag} -> {bool(item.get(flag))}')

    old_robots = by_id(previous, 'robots')
    for robot_id, robot in by_id(current, 'robots').items():
        old_robot = old_robots.get(robot_id)
        if old_robot is None:
            triggers.append(f'new robot {robot_id}')
            continue

        old_status = _status_type(old_robot.get('status'))
        new_status = _status_type(robot.get('status'))
        if old_status != new_status:
            triggers.append(f'{robot_id} status {old_status} -> {new_status}')
        if old_robot.get('task') is not None and robot.get('task') is None:
            triggers.append(f'{robot_id} finished {old_robot["task"]}')

    return triggers


def _status_type(status):
    if isinstance(status, dict):
        return status.get('type')
    return status


class ConventionalPlannerNode(Node):
    def __init__(self):
        super().__init__('conventional_planner')
        params = {
            'world_state_topic': '/team/world_state',
            'plan_topic': '/team/plan',
            'replan_period_s': 20.0,
        }
        for name, default in params.items():
            params[name] = self.declare_parameter(name, default).value

        self.replan_period_s = float(params['replan_period_s'])
        if self.replan_period_s <= 0:
            raise ValueError('replan_period_s must be greater than zero')
        self._state = None
        self._last_plan_end = time.monotonic()

        self.plan_pub = self.create_publisher(String, params['plan_topic'], 10)
        self.create_subscription(
            String, params['world_state_topic'], self.on_world_state, 10)
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(
            f'conventional planner up; waiting for {params["world_state_topic"]}; '
            f'periodic replanning every {self.replan_period_s:g} s')

    def on_world_state(self, msg):
        try:
            state = json.loads(msg.data)
        except json.JSONDecodeError as error:
            self.get_logger().warning(f'ignoring world state that is not JSON: {error}')
            return

        triggers = replan_triggers(self._state, state)
        self._state = state
        if triggers:
            self.run_plan(triggers)

    def on_timer(self):
        if (self._state is not None
                and time.monotonic() - self._last_plan_end >= self.replan_period_s):
            self.run_plan([f'periodic ({self.replan_period_s:g} s)'])

    def run_plan(self, triggers):
        self.get_logger().info(f'planning; triggers: {triggers}')
        try:
            plan = json.loads(assign_tasks(json.dumps(self._state)))
            errors = validate_plan(plan, self._state)
        except Exception as error:
            self.get_logger().error(f'could not plan from world state: {error}')
        else:
            if errors:
                self.get_logger().error(f'planner produced an invalid plan: {errors}')
                return
            self.plan_pub.publish(String(data=json.dumps(plan)))
            self.get_logger().info(f'published plan: {plan}')
        finally:
            self._last_plan_end = time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = ConventionalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()