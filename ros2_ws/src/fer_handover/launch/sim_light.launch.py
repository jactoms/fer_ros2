"""
Light MuJoCo bringup for Follow and handover runs (lower CPU load).

fer_manipulation.launch.py without what these runs never use. The platform launch files stay
unchanged.

Starts, reusing the platform launch files:
  - fer_ros2_bringup fer_moveit_and_control.launch.py  (MuJoCo, ros2_control, move_group, RViz)
  - fer_world_model world_model.launch.py              (world model only: perception none)
  - fer_moveit fer_moveit_motion_server.launch.py      (/motion/*, once the controllers are up)
Not started: grasp_planner, gripper_server, mock_perception (nothing is gripped or detected). The
world model stays: MotionServer plans every move against its snapshot.

joint_state_rate (default 200 Hz; '' keeps 1000 Hz): once the controllers are active,
joint_state_broadcaster alone is reloaded with this update rate (a temporary parameter file after
the package controller files); the controllers keep 1000 Hz. /joint_states and
robot_state_publisher's /tf then come at this rate, which every /tf listener has to decode.
Servo and the motion server read /joint_states, so their arm state can be up to 1/rate old.

Measured on a 12-thread laptop (robot + hand estimator idle): the sim stack took 8.4 cores
with fer_manipulation.launch.py and 3.8 with these settings.
Each difference from fer_manipulation.launch.py is logged as a NON-DEFAULT warning at start.

    ros2 launch fer_handover sim_light.launch.py
    ros2 launch fer_handover sim_light.launch.py joint_state_rate:=''   # broadcaster at 1000 Hz
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch.logging
import yaml

FIXED = {'hardware': 'mujoco'}


def _share(pkg: str, *path: str) -> str:
    return os.path.join(get_package_share_directory(pkg), *path)


def _include(pkg: str, file: str, arguments: dict) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(_share(pkg, 'launch', file)),
        launch_arguments=arguments.items())


def _arguments(file: str):
    source = PythonLaunchDescriptionSource(_share('fer_ros2_bringup', 'launch', file))
    return source.try_get_launch_description_without_context().get_launch_arguments()


def _moveit_and_control_arguments():
    """fer_moveit_and_control's arguments with fer_manipulation's defaults (the same robot)."""
    manipulation = {a.name: a for a in _arguments('fer_manipulation.launch.py')}
    return [manipulation.get(a.name, a) for a in _arguments('fer_moveit_and_control.launch.py')
            if a.name not in FIXED]


def _rate_file(rate: str) -> str:
    controllers = _share('fer_ros2_bringup', 'config', 'fer_controllers.yaml')
    with open(controllers) as f:
        manager = int(yaml.safe_load(f)['controller_manager']['ros__parameters']['update_rate'])
    hz = int(rate)
    if hz <= 0 or manager % hz != 0:
        raise RuntimeError(f'joint_state_rate must divide the controller manager rate {manager}, '
                           f'got {rate}')
    out = tempfile.NamedTemporaryFile('w', suffix='_joint_state_rate.yaml', delete=False)
    yaml.safe_dump({'joint_state_broadcaster': {'ros__parameters': {'update_rate': hz}}}, out)
    out.close()
    return out.name


def launch_setup(context, moveit_args):
    get = context.launch_configurations.get
    logger = launch.logging.get_logger('fer_handover.sim_light')
    logger.warning('NON-DEFAULT (sim_light): grasp_planner, gripper_server and mock_perception '
                   'not started; perception none')
    hand_control_type = get('hand_control_type')
    server_log_level = get('server_log_level')

    moveit = _include('fer_ros2_bringup', 'fer_moveit_and_control.launch.py',
                      {**{a.name: get(a.name) for a in moveit_args}, **FIXED})
    world_model = _include('fer_world_model', 'world_model.launch.py', {
        'use_sim_time': 'true', 'log_level': server_log_level, 'perception': 'none',
        'params_file': get('world_model_params_file'), 'fixtures_file': get('fixtures_file')})
    motion_server = _include('fer_moveit', 'fer_moveit_motion_server.launch.py', {
        'hardware': 'mujoco', 'log_level': server_log_level,
        'params_file': get('motion_server_params_file'),
        'command_out_topic': get('motion_server_command_out_topic')})

    # As fer_manipulation.launch.py: activate the arm and gripper controllers once the hardware
    # launch has loaded them inactive, then start the motion server.
    activate = ExecuteProcess(
        cmd=['ros2', 'control', 'switch_controllers', '--strict', '--activate',
             f"{get('arm_control_type')}_trajectory_controller",
             f'gripper_{hand_control_type}_controller'],
        output='both')
    after_activation = [motion_server]
    rate = get('joint_state_rate')
    if rate:
        files = [_share('fer_ros2_bringup', 'config', f)
                 for f in ('fer_controllers.yaml', 'fer_controllers_gripper.yaml')]
        files.append(_rate_file(rate))
        reload_broadcaster = ExecuteProcess(
            cmd=['bash', '-c',
                 'ros2 control switch_controllers --strict --deactivate joint_state_broadcaster'
                 ' && ros2 control unload_controller joint_state_broadcaster'
                 ' && ros2 run controller_manager spawner joint_state_broadcaster '
                 + ' '.join(f'--param-file {f}' for f in files)],
            output='both')
        logger.warning(f'NON-DEFAULT (sim_light): joint_state_broadcaster at {rate} Hz '
                       '(default 1000 Hz, the controller manager rate); controllers stay at '
                       '1000 Hz')
        after_activation = [reload_broadcaster]

    def on_inactive_spawner(event, context):
        if '--inactive' in event.cmd and event.returncode == 0:
            return [activate]
        return None

    def on_exit_start(target, actions):
        def handler(event, context):
            return actions if event.returncode == 0 else None
        return RegisterEventHandler(OnProcessExit(target_action=target, on_exit=handler))

    actions = [moveit, world_model,
               RegisterEventHandler(OnProcessExit(on_exit=on_inactive_spawner)),
               on_exit_start(activate, after_activation)]
    if rate:
        actions.append(on_exit_start(after_activation[0], [motion_server]))
    return actions


def generate_launch_description() -> LaunchDescription:
    moveit_args = _moveit_and_control_arguments()
    declared = [DeclareLaunchArgument(a.name, default_value=a.default_value,
                                      description=a.description) for a in moveit_args]
    declared += [
        DeclareLaunchArgument(
            'joint_state_rate', default_value='200',
            description="joint_state_broadcaster rate in Hz (a divisor of 1000); '' keeps "
                        '1000 Hz.'),
        DeclareLaunchArgument(
            'server_log_level', default_value='info',
            description='Log level of the world model and the motion server.'),
        DeclareLaunchArgument(
            'world_model_params_file',
            default_value=_share('fer_world_model', 'config', 'world_model.yaml'),
            description='World model parameters.'),
        DeclareLaunchArgument(
            'fixtures_file', default_value=_share('fer_world_model', 'config', 'fixtures.yaml'),
            description="Fixed objects (the table the FER stands on); '' for none."),
        DeclareLaunchArgument(
            'motion_server_params_file', default_value='',
            description="Motion server parameters; '' selects fer_moveit_motion_server.yaml."),
        DeclareLaunchArgument(
            'motion_server_command_out_topic', default_value='',
            description="Joint trajectory topic of Follow (moveit_servo.command_out_topic); '' "
                        'keeps the motion server parameters.'),
    ]
    return LaunchDescription(declared + [
        OpaqueFunction(function=launch_setup, args=[moveit_args])])
