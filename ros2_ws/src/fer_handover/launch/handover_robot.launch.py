"""
The handover on the real FER, stage by stage (NON-DEFAULT setup for the robot).

Starts the robot (fer_ros2_bringup fer_manipulation.launch.py, every argument forwarded,
hardware:=real by default) and what the chosen stage needs. Nothing moves at start: the arm moves
only on goals the operator sends. The launch prints them for the stage, and Ctrl+C on a sent goal
cancels it.

    ros2 launch fer_handover handover_robot.launch.py robot_ip:=<FCI address> stage:=B

Stages:
  A  robot only. Home with MoveToJoints.
  B  + a static goal at static_goal_xyz in base, published on /static_goal (nav_msgs/Odometry,
     stamp 0 = static; also TF static_goal for RViz). Follow it.
  C  + the scenario hand without MuJoCo (fer_hand_mjc, backend kinematic, waits for
     /hand_mjc/start), the hand estimator, the handover target and the success detector.
     Follow /handover_target/odometry. Nobody within reach.
  D  robot only, standing still. The tracker bridge publishes the hand on tracker_topic
     (geometry_msgs/PoseWithCovarianceStamped, in base or a frame TF knows). Record;
     fer_handover does not run, so the bag holds only the raw hand.
  E  + the hand estimator, the handover target and the success detector on the tracker's hand.
     Follow /hand_estimator/odometry.
  F  as E. Follow /handover_target/odometry (anticipation v1).

The robot setup, logged at start with a NON-DEFAULT warning for every difference from the package
defaults:
  - Follow shaping profile conservative, in MuJoCo as well (the package uses max_sim90 there),
    so a rehearsal in the simulation moves as the robot will;
  - Follow feed-forward ahead band off (0);
  - the workspace box and the speed cap as in the package (no fixed cap);
  - retreat_reference person with person_direction (the package default is base);
  - no tracker-fault injector, anticipation v1, orientation HOLD unless orientation_mode:=full;
  - release_source auto; manual is the fallback if the success detector misfires on the real
    tracker's noise. The release signal only ends the handover; it does not open the gripper.

The motion server parameters are applied to a temporary copy of fer_moveit's parameters; an
explicit motion_server_params_file is used as it is. robot:=false starts only the stage's own
nodes, for a robot started elsewhere (its motion server keeps the parameters it was started with).
The setup of every run is also written to the launch log folder (handover_robot_setup.yaml).

hardware:=mock (with arm_control_type:=position hand_control_type:=position) checks the launch
without the robot; Follow answers UNSUPPORTED there. hardware:=mujoco rehearses a stage in the
simulation.

One clock: the stage's nodes run with use_sim_time = (hardware == mujoco), as
fer_manipulation.launch.py sets it for the robot (on the real robot: wall time).
"""
import os
import tempfile
from typing import Dict, List

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch.logging
from launch_ros.actions import Node
import yaml

STAGES = ('A', 'B', 'C', 'D', 'E', 'F')
ROBOT_DEFAULTS = {'hardware': 'real'}
HAND_DEFAULTS = {'backend': 'kinematic', 'viewer': 'false'}
HAND_OWN = {'scenario', 'seed', 'autostart', 'use_sim_time'}
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
MOTION = {
    'follow_shaping_profile': 'conservative',
    'follow_shaping_profile_mujoco': '',
    'follow_feedforward_ahead_band': 0.0,
}
MOTION_REPORTED = ('follow_max_speed', 'follow_workspace_min', 'follow_workspace_max',
                   'follow_workspace_reach_radius')
TARGET_TOPIC = {'B': '/static_goal', 'C': '/handover_target/odometry',
                'E': '/hand_estimator/odometry', 'F': '/handover_target/odometry'}
RECORD_TOPICS = ['/tf', '/tf_static', '/joint_states', '/motion/follow/_action/feedback',
                 '/motion/follow/_action/status', '/hand_estimator/odometry',
                 '/handover_target/odometry', '/handover_target/state', '/handover_settled/state',
                 '/handover/release', '/hand_mjc/event']


def _share(pkg: str, *path: str) -> str:
    return os.path.join(get_package_share_directory(pkg), *path)


def _included_arguments(path: str):
    source = PythonLaunchDescriptionSource(path)
    return source.try_get_launch_description_without_context().get_launch_arguments()


def _scenarios() -> List[str]:
    folder = _share('fer_hand_mjc', 'scenarios')
    return sorted(f[:-5] for f in os.listdir(folder)
                  if f.endswith('.yaml') and f != 'regions.yaml')


def _numbers(name: str, value: str, sizes) -> List[float]:
    """Comma- or space-separated numbers; raise unless their count is one of sizes."""
    items = value.replace(',', ' ').split()
    try:
        numbers = [float(v) for v in items]
    except ValueError:
        raise RuntimeError(f'{name}: not a number list: {value!r}')
    if len(numbers) not in sizes:
        raise RuntimeError(f'{name}: {" or ".join(map(str, sizes))} values expected, got '
                           f'{len(numbers)}: {value!r}')
    return numbers


def _node_params(path: str, node: str) -> Dict:
    with open(path) as f:
        return yaml.safe_load(f)[node]['ros__parameters']


def _motion_params(setup: Dict, warn) -> str:
    """fer_moveit's motion server parameters with the robot setup (temporary file)."""
    with open(_share('fer_moveit', 'config', 'fer_moveit_motion_server.yaml')) as f:
        data = yaml.safe_load(f)
    params = data[next(iter(data))]['ros__parameters']
    for name, value in MOTION.items():
        if params.get(name) != value:
            warn(f'NON-DEFAULT (robot setup): motion server {name} {value!r} '
                 f'(package {params.get(name)!r})')
        params[name] = value
        setup['motion_server'][name] = value
    for name in MOTION_REPORTED:
        setup['motion_server'][name] = params.get(name)
    out = tempfile.NamedTemporaryFile('w', suffix='_motion_robot.yaml', delete=False)
    yaml.safe_dump(data, out)
    out.close()
    return out.name


def _commands(stage: str, setup: Dict) -> List[str]:
    """Return the operator's commands for the stage, in order."""
    home = ('ros2 action send_goal /motion/move_to_joints fer_interfaces/action/MoveToJoints '
            f'"{{joints: {{positions: {HOME}}}, speed_scaling: {setup["home_speed_scaling"]}}}"')
    lines = [f'home: {home}']
    if stage in TARGET_TOPIC:
        goal = (f'{{target_topic: {TARGET_TOPIC[stage]}, '
                f'speed_scaling: {setup["speed_scaling"]}, '
                f'orientation_mode: {1 if setup["orientation_mode"] == "full" else 0}, '
                f'offset: {{z: {setup["offset_z"]}}}}}')
        lines.append('follow (Ctrl+C cancels = the normal end): ros2 action send_goal '
                     f'/motion/follow fer_interfaces/action/Follow "{goal}" --feedback')
    if stage == 'C':
        lines.append('start the hand (after Follow runs; again for the next run): '
                     'ros2 topic pub --once /hand_mjc/start std_msgs/msg/Empty')
    if stage in ('C', 'E', 'F'):
        lines.append('release by hand (release_source manual): ros2 topic pub --once '
                     '/handover/release std_msgs/msg/Header "{frame_id: manual}"')
    topics = ' '.join(RECORD_TOPICS
                      + ([setup['tracker_topic']] if stage in ('D', 'E', 'F') else []))
    lines.append(f'record: ros2 bag record --include-hidden-topics -o <bag name> {topics}')
    return lines


def launch_setup(context, robot_args, hand_args):
    get = context.launch_configurations.get
    logger = launch.logging.get_logger('handover_robot')
    warn = logger.warning
    stage = get('stage')
    hardware = get('hardware')
    clock = {'use_sim_time': hardware == 'mujoco'}  # as fer_manipulation.launch.py
    with_robot = get('robot').lower() == 'true'
    speed = float(get('speed_scaling'))
    home_speed = float(get('home_speed_scaling'))
    for name, value in (('speed_scaling', speed), ('home_speed_scaling', home_speed)):
        if not 0.0 < value <= 1.0:
            raise RuntimeError(f'{name} must be in (0, 1], got {value}')
    if with_robot and hardware == 'real' and not get('robot_ip'):
        raise RuntimeError('hardware:=real needs robot_ip:=<FCI address> (or robot:=false for a '
                           'robot started elsewhere)')
    mode = get('orientation_mode')
    if mode == 'full' and speed > 0.3:
        warn(f'orientation_mode full at speed_scaling {speed}: FULL overshoots fast turns; the '
             'robot setup uses FULL only at speed_scaling <= 0.3')

    setup = {'stage': stage, 'hardware': hardware, 'robot': with_robot,
             'speed_scaling': speed, 'home_speed_scaling': home_speed, 'orientation_mode': mode,
             'offset_z': float(get('offset_z')), 'use_sim_time': clock['use_sim_time'],
             'tracker_topic': get('tracker_topic'),
             'motion_server': {}, 'handover': {}}
    nodes = []

    if with_robot:
        robot = {a.name: get(a.name) for a in robot_args}
        if robot.get('motion_server_params_file'):
            warn('motion_server_params_file given: used as it is, the robot setup of the motion '
                 f"server is not applied ({robot['motion_server_params_file']})")
            setup['motion_server'] = {'params_file': robot['motion_server_params_file']}
        else:
            robot['motion_server_params_file'] = _motion_params(setup, warn)
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_share('fer_ros2_bringup', 'launch',
                                                 'fer_manipulation.launch.py')),
            launch_arguments={k: v for k, v in robot.items() if v != ''}.items()))
    else:
        warn('robot:=false: the robot must be running already; its motion server keeps its own '
             'parameters (package defaults on hardware:=real: conservative, ahead band off, '
             'workspace box)')

    if stage == 'B':
        xyz = _numbers('static_goal_xyz', get('static_goal_xyz'), (3,))
        setup['static_goal_xyz'] = xyz
        nodes.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='static_goal',
            output='log',
            arguments=['--x', str(xyz[0]), '--y', str(xyz[1]), '--z', str(xyz[2]),
                       '--frame-id', 'base', '--child-frame-id', 'static_goal'],
            parameters=[clock]))
        # Follow's target: the same point as nav_msgs/Odometry, stamp 0 (static, always current).
        odometry = (f'{{header: {{frame_id: base}}, child_frame_id: static_goal, pose: {{pose: '
                    f'{{position: {{x: {xyz[0]}, y: {xyz[1]}, z: {xyz[2]}}}, '
                    f'orientation: {{w: 1.0}}}}}}}}')
        nodes.append(ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '-r', '20', '/static_goal', 'nav_msgs/msg/Odometry',
                 odometry],
            name='static_goal_topic', output='log'))

    if stage == 'C':
        hand = {a.name: get(a.name) for a in hand_args}
        hand.update(scenario=get('scenario'), seed=get('seed'), autostart='false',
                    use_sim_time=str(clock['use_sim_time']).lower())
        setup['hand'] = {'scenario': get('scenario'), 'seed': int(get('seed')),
                         'backend': hand.get('backend')}
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(_share('fer_hand_mjc', 'launch', 'hand_mjc.launch.py')),
            launch_arguments={k: v for k, v in hand.items() if v != ''}.items()))

    if stage in ('C', 'E', 'F'):
        params_file = get('handover_params_file')
        target = _node_params(params_file, 'handover_target')
        settled = _node_params(params_file, 'handover_settled')
        direction = _numbers('person_direction', get('person_direction'), (2, 3))
        direction = [float(v) for v in (direction + [0.0])[:3]]
        offset = [0.0, 0.0, setup['offset_z']]
        changes = {
            'retreat_reference': (get('retreat_reference'), target.get('retreat_reference')),
            'person_direction': (direction, [float(v) for v in target.get('person_direction')]),
            'release_source': (get('release_source'), settled.get('release_source')),
        }
        for name, (value, package) in changes.items():
            if value != package:
                warn(f'NON-DEFAULT (robot setup): {name} {value} (package {package})')
            setup['handover'][name] = value
        setup['handover'].update(params_file=params_file, faults=False, anticipation='v1')
        log = ['--ros-args', '--log-level', get('server_log_level') or 'info']
        nodes += [
            Node(package='fer_handover', executable='hand_estimator', name='hand_estimator',
                 output='both', arguments=log,
                 parameters=[params_file, {'input_topic': '/hand_mjc/pose' if stage == 'C'
                                           else get('tracker_topic')}, clock]),
            Node(package='fer_handover', executable='handover_target', name='handover_target',
                 output='both', arguments=log,
                 parameters=[params_file, {'offset': offset,
                                           'retreat_reference': get('retreat_reference'),
                                           'person_direction': direction}, clock]),
            Node(package='fer_handover', executable='handover_settled', name='handover_settled',
                 output='both', arguments=log,
                 parameters=[params_file, {'offset': offset,
                                           'release_source': get('release_source')},
                             clock]),
        ]

    path = os.path.join(launch.logging.launch_config.log_dir, 'handover_robot_setup.yaml')
    with open(path, 'w') as f:
        yaml.safe_dump(setup, f, sort_keys=False)
    logger.info(f'handover robot, stage {stage}: setup {setup} (written to {path})')
    for line in _commands(stage, setup):
        logger.info(f'stage {stage} {line}')
    return nodes


def generate_launch_description() -> LaunchDescription:
    robot_args = _included_arguments(_share('fer_ros2_bringup', 'launch',
                                            'fer_manipulation.launch.py'))
    robot_names = {a.name for a in robot_args}
    hand_args = [a for a in _included_arguments(_share('fer_hand_mjc', 'launch',
                                                       'hand_mjc.launch.py'))
                 if a.name not in HAND_OWN and a.name not in robot_names]
    declared = []
    for a in robot_args:
        declared.append(DeclareLaunchArgument(
            a.name, default_value=ROBOT_DEFAULTS.get(a.name, a.default_value),
            description=a.description))
    for a in hand_args:
        declared.append(DeclareLaunchArgument(
            a.name, default_value=HAND_DEFAULTS.get(a.name, a.default_value),
            description=f'Stage C hand: {a.description}'))
    declared += [
        DeclareLaunchArgument('stage', default_value='A', choices=list(STAGES),
                              description='A home, B static goal, C scenario hand, D tracker '
                                          'recording, E Follow the tracked hand, F anticipation '
                                          'v1.'),
        DeclareLaunchArgument('robot', default_value='true', choices=['true', 'false'],
                              description="true: start the robot too; false: only the stage's "
                                          'nodes, for a robot started elsewhere.'),
        DeclareLaunchArgument('speed_scaling', default_value='0.2',
                              description='Follow speed_scaling in the printed goal (fraction of '
                                          'the joint velocity limits).'),
        DeclareLaunchArgument('home_speed_scaling', default_value='0.1',
                              description='MoveToJoints speed_scaling in the printed home goal.'),
        DeclareLaunchArgument('orientation_mode', default_value='hold', choices=['hold', 'full'],
                              description='Follow orientation mode in the printed goal.'),
        DeclareLaunchArgument('offset_z', default_value='0.10',
                              description='Gripper above the hand, m (Follow goal offset; also '
                                          'the target and the success detector).'),
        DeclareLaunchArgument('static_goal_xyz', default_value='0.40 0.0 0.35',
                              description='Stage B: static_goal in base, m (the goal point is '
                                          'offset_z above it; inside the workspace box).'),
        DeclareLaunchArgument('scenario', default_value='R5_slow_reach', choices=_scenarios(),
                              description='Stage C: hand scenario (fer_hand_mjc/scenarios).'),
        DeclareLaunchArgument('seed', default_value='1', description='Stage C: scenario seed.'),
        DeclareLaunchArgument('tracker_topic', default_value='/hand/pose',
                              description="Stages D-F: the tracker bridge's hand measurements "
                                          '(geometry_msgs/PoseWithCovarianceStamped).'),
        DeclareLaunchArgument('retreat_reference', default_value='person',
                              choices=['base', 'reach_start', 'person'],
                              description="Stop rules' reference (robot setup person; package "
                                          'default base).'),
        DeclareLaunchArgument('person_direction', default_value='1.0 0.0 0.0',
                              description='Robot -> person direction in base (x y [z]); measure '
                                          'where the person stands.'),
        DeclareLaunchArgument('release_source', default_value='auto', choices=['auto', 'manual'],
                              description='Release signal from the success detector or by hand '
                                          '(the fallback).'),
        DeclareLaunchArgument('handover_params_file',
                              default_value=_share('fer_handover', 'config',
                                                   'hand_estimator.yaml'),
                              description='Parameters of the fer_handover nodes.'),
    ]
    return LaunchDescription(declared + [
        OpaqueFunction(function=launch_setup, args=[robot_args, hand_args])])
