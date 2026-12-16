"""
Hand estimator (robot_localization's EKF), optionally the handover target and the success detector.

The estimator is robot_localization's ekf_node, started as "hand_estimator" with the parameters of
params_file (section hand_estimator) and its output remapped to /hand_estimator/odometry, the topic
handover_target and handover_settled read. input_topic sets both its measurement (pose0) and
handover_target's measurement_topic (the lost-hand check).

use_sim_time:=true when the hand and the robot run in MuJoCo: every node on the one /clock.
"""
from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs) -> List[Node]:
    params_file = LaunchConfiguration('params_file').perform(context)
    log_level = LaunchConfiguration('log_level').perform(context)
    input_topic = LaunchConfiguration('input_topic').perform(context)
    target = LaunchConfiguration('target').perform(context).lower() == 'true'
    settled = LaunchConfiguration('settled').perform(context).lower() == 'true'
    release_source = LaunchConfiguration('release_source').perform(context)
    retreat_reference = LaunchConfiguration('retreat_reference').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower()
    if use_sim_time not in ('true', 'false'):
        raise ValueError("use_sim_time must be 'true' or 'false'")
    sim_time = {'use_sim_time': use_sim_time == 'true'}

    nodes = [
        Node(package='robot_localization', executable='ekf_node', name='hand_estimator',
             output='both', arguments=['--ros-args', '--log-level', log_level],
             parameters=[params_file, {'pose0': input_topic} if input_topic else {}, sim_time],
             remappings=[('odometry/filtered', '/hand_estimator/odometry')]),
    ]
    if target:
        overrides = {'retreat_reference': retreat_reference} if retreat_reference else {}
        if input_topic:
            overrides['measurement_topic'] = input_topic
        nodes.append(
            Node(package='fer_handover', executable='handover_target', name='handover_target',
                 output='both', arguments=['--ros-args', '--log-level', log_level],
                 parameters=[params_file, overrides, sim_time]))
    if settled:
        overrides = {'release_source': release_source} if release_source else {}
        nodes.append(
            Node(package='fer_handover', executable='handover_settled', name='handover_settled',
                 output='both', arguments=['--ros-args', '--log-level', log_level],
                 parameters=[params_file, overrides, sim_time]))
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('fer_handover'), 'config', 'hand_estimator.yaml']),
            description='Parameters of hand_estimator, handover_target and handover_settled.'),
        DeclareLaunchArgument('log_level', default_value='info', description='ROS log level.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true: every node on /clock (hand and robot in MuJoCo); false: wall '
                        'time.'),
        DeclareLaunchArgument(
            'input_topic', default_value='',
            description="The hand's measurements (PoseWithCovarianceStamped, with their "
                        "covariance); '' keeps params_file (/hand/pose)."),
        DeclareLaunchArgument(
            'target', default_value='false',
            description='true: also start handover_target (the frame Follow follows).'),
        DeclareLaunchArgument(
            'settled', default_value='false',
            description='true: also start handover_settled (success -> release signal).'),
        DeclareLaunchArgument(
            'release_source', default_value='',
            description="auto or manual; '' keeps params_file."),
        DeclareLaunchArgument(
            'retreat_reference', default_value='',
            description="handover_target stop rule: base or person; '' keeps params_file."),
        OpaqueFunction(function=launch_setup),
    ])
