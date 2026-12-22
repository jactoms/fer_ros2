"""
Runs test_gripper_age_nodes against handover_target and handover_settled.

gripper_source:=tf (default) or topic: where both nodes take the gripper from; the binary then
publishes it only there (TF, or the motion server's /motion/tcp_pose), so a node that looked at the
other source would see no gripper and every test would fail.
"""
import os
import unittest

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    """Start both nodes (package configuration) and the gtest binary in their own domain."""
    config = PathJoinSubstitution(
        [FindPackageShare('fer_handover'), 'config', 'hand_estimator.yaml'])
    # The binary stands in for the motion server; no raw measurements, so no lost-hand check.
    source = LaunchConfiguration('gripper_source')
    overrides = {'workspace_from': '/fake_motion_server', 'measurement_topic': '',
                 'gripper_source': source}
    target = Node(package='fer_handover', executable='handover_target', output='screen',
                  parameters=[config, overrides])
    settled = Node(package='fer_handover', executable='handover_settled', output='screen',
                   parameters=[config, {'gripper_source': source}])
    gtest = launch_testing.actions.GTest(
        path=LaunchConfiguration('test_binary'), timeout=100.0, output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('test_binary', description='Path to test_gripper_age_nodes.'),
        DeclareLaunchArgument('gripper_source', default_value='tf', choices=['tf', 'topic'],
                              description='Where the nodes and the binary put the gripper.'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(1 + os.getpid() % 100)),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('GRIPPER_SOURCE', source),
        target,
        settled,
        gtest,
        launch_testing.actions.ReadyToTest(),
    ]), {'gtest': gtest}


class TestGripperAgeNodes(unittest.TestCase):
    """Wait for the gtest binary."""

    def test_gtest_finishes(self, proc_info, gtest):
        """Give the gtest binary time to run all tests."""
        proc_info.assertWaitForShutdown(process=gtest, timeout=110)


@launch_testing.post_shutdown_test()
class TestGripperAgeNodesResult(unittest.TestCase):
    """Check the gtest binary's exit code."""

    def test_gtest_passed(self, proc_info, gtest):
        """All gtests passed."""
        launch_testing.asserts.assertExitCodes(proc_info, process=gtest)
