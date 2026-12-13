"""
Hand estimator (Kalman filter), optional fault injector and handover target.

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
    faults = LaunchConfiguration('faults').perform(context).lower() == 'true'
    horizon = LaunchConfiguration('horizon').perform(context)
    seed = LaunchConfiguration('seed').perform(context)
    target = LaunchConfiguration('target').perform(context).lower() == 'true'
    settled = LaunchConfiguration('settled').perform(context).lower() == 'true'
    release_source = LaunchConfiguration('release_source').perform(context)
    retreat_reference = LaunchConfiguration('retreat_reference').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower()
    if use_sim_time not in ('true', 'false'):
        raise ValueError("use_sim_time must be 'true' or 'false'")
    sim_time = {'use_sim_time': use_sim_time == 'true'}

    estimator = {'input_topic': '/hand_noisy/pose'} if faults else {}
    if horizon:
        estimator['horizon'] = float(horizon)
    nodes = [
        Node(package='fer_handover', executable='hand_estimator', name='hand_estimator',
             output='both', arguments=['--ros-args', '--log-level', log_level],
             parameters=[params_file, estimator, sim_time]),
    ]
    if faults:
        overrides = {'seed': int(seed)} if seed else {}
        nodes.append(
            Node(package='fer_handover', executable='hand_faults', name='hand_faults',
                 output='both', arguments=['--ros-args', '--log-level', log_level],
                 parameters=[params_file, overrides, sim_time]))
    if target:
        overrides = {'retreat_reference': retreat_reference} if retreat_reference else {}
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
            description='Parameters of hand_estimator, hand_faults and handover_target.'),
        DeclareLaunchArgument('log_level', default_value='info', description='ROS log level.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true: every node on /clock (hand and robot in MuJoCo); false: wall '
                        'time.'),
        DeclareLaunchArgument(
            'faults', default_value='false',
            description='true: start hand_faults (/hand/pose -> /hand_noisy/pose) and filter '
                        'its output.'),
        DeclareLaunchArgument(
            'horizon', default_value='',
            description="Prediction horizon of hand_predicted in s; '' keeps params_file."),
        DeclareLaunchArgument(
            'seed', default_value='', description="Seed of hand_faults; '' keeps params_file."),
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
            description="handover_target stop rule: base, reach_start or person; '' keeps "
                        'params_file.'),
        OpaqueFunction(function=launch_setup),
    ])
