import json
import time
import unittest
from pathlib import Path

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.markers
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String


WORLD_STATE_TOPIC = '/conventional_planner_e2e/world_state'
PLAN_TOPIC = '/conventional_planner_e2e/plan'


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    planner = launch_ros.actions.Node(
        package='conventional_planner',
        executable='planner_node',
        name='conventional_planner_e2e',
        output='screen',
        parameters=[{
            'world_state_topic': WORLD_STATE_TOPIC,
            'plan_topic': PLAN_TOPIC,
            'replan_period_s': 3600.0,
        }],
    )
    return launch.LaunchDescription([
        planner,
        launch_testing.actions.ReadyToTest(),
    ])


class TestConventionalPlannerTopics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        if rclpy.ok():
            rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('conventional_planner_e2e_test_client')
        self.received_plans = []
        self.plan_subscription = self.node.create_subscription(
            String, PLAN_TOPIC, lambda message: self.received_plans.append(message.data), 10)
        self.world_state_publisher = self.node.create_publisher(
            String, WORLD_STATE_TOPIC, 10)

    def tearDown(self):
        self.node.destroy_node()

    def test_sample_world_state_flows_through_ros_topics(self):
        sample_path = Path(get_package_share_directory('conventional_planner')) / 'config' / 'sample_world_state.json'
        world_state = sample_path.read_text(encoding='utf-8')
        message = String(data=world_state)

        deadline = time.monotonic() + 15.0
        while (time.monotonic() < deadline
               and self.world_state_publisher.get_subscription_count() == 0):
            rclpy.spin_once(self.node, timeout_sec=0.1)

        while time.monotonic() < deadline and not self.received_plans:
            self.world_state_publisher.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.1)

        self.assertGreater(
            self.world_state_publisher.get_subscription_count(), 0,
            f'planner did not subscribe to {WORLD_STATE_TOPIC}')
        self.assertGreater(
            self.plan_subscription.get_publisher_count(), 0,
            f'planner did not publish on {PLAN_TOPIC}')
        self.assertTrue(self.received_plans, f'no plan received on {PLAN_TOPIC}')

        plan = json.loads(self.received_plans[0])
        self.assertEqual(plan, {'robot1': 'HOLD:S1', 'robot2': 'CROSS:D1'})


@launch_testing.post_shutdown_test()
class TestConventionalPlannerShutdown(unittest.TestCase):
    def test_planner_exits_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
