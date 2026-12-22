#!/usr/bin/env python3
"""
Follow's reaction delay, measured the same way on the real FER and in MuJoCo.

Needs the robot stack with the motion server and effort_trajectory_controller active, e.g.
    ros2 launch fer_handover handover_robot.launch.py stage:=A robot_ip:=<FCI address>
    ros2 launch fer_handover handover_robot.launch.py stage:=A hardware:=mujoco
Per condition (every amplitude with every speed_scaling):
  1. home (MoveToJoints, unless --no-home);
  2. Follow the target (published here: nav_msgs/Odometry, stamped, zero velocity) at its centre
     until the TCP has settled;
  3. start a bag of the target, Follow's joint command, the controller state and the TCP pose;
  4. step the target --steps times, centre -> +amplitude -> centre -> -amplitude ..., each held
     --hold s;
  5. cancel Follow, stop the bag, analyse it (analyze_follow_delay.py).
Everything goes to <out>/<date>_<time>_<hardware>[_<label>]/: one bag per condition and run.json
(setup, motion server parameters, per-step and median delays), written after every condition.
<out> defaults to the experiments repository, ~/data/fer_handover_experiments/results/<hardware>/
follow_delay (results/real/ is in its git, the bags through Git LFS; results/mujoco/ is not).
compare_follow_delay.py relates runs, e.g. the robot and MuJoCo.

The hardware comes from the motion server's parameters; in MuJoCo this node runs on the
simulation's clock. On the real robot the run asks before it moves (--yes skips that): keep the
user stop at hand.

Run inside the container (ROS sourced):
    python3 run_follow_delay.py
    python3 run_follow_delay.py --amplitudes 0.03 0.05 0.08 --speed-scalings 0.1 0.2
"""
import argparse
from collections import Counter
import datetime
import json
import os
import signal
import subprocess
import sys
import threading
import time

import analyze_follow_delay as analysis  # next to this script, on sys.path when run by path
from fer_interfaces.action import Follow, MoveToJoints
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, ListParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions

SERVER = '/fer_moveit_motion_server'
OUT_DEFAULT = '~/data/fer_handover_experiments/results/{hardware}/follow_delay'
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
AXES = {'x': 0, 'y': 1, 'z': 2}
PATTERN = (0.0, 1.0, 0.0, -1.0)  # target offset per step, in amplitudes
SETTLE_DISTANCE = 0.003  # m, Follow's distance below which the TCP counts as settled
SETTLE_TIME = 0.5  # s it must stay below
SETTLE_TIMEOUT = 20.0  # s
PARAMS = ('hardware', 'follow_shaping_profile', 'follow_shaping_profile_mujoco',
          'follow_stop_delay', 'follow_stop_acceleration', 'follow_stop_rotation_acceleration',
          'follow_approach_acceleration', 'follow_gain', 'follow_max_speed', 'follow_tcp_source',
          'follow_joint_topic', 'follow_tcp_pose_topic', 'follow_feedforward_ahead_band',
          'follow_workspace_min', 'follow_workspace_max', 'moveit_servo.publish_period',
          'moveit_servo.max_expected_latency', 'moveit_servo.command_out_topic')
STATUS = {getattr(Follow.Feedback, n): n[len('STATUS_'):].lower()
          for n in dir(Follow.Feedback) if n.startswith('STATUS_')}


class Aborted(Exception):
    pass


def value_of(p):
    """Python value of an rcl_interfaces ParameterValue; None if not set."""
    return {ParameterType.PARAMETER_BOOL: lambda: p.bool_value,
            ParameterType.PARAMETER_INTEGER: lambda: p.integer_value,
            ParameterType.PARAMETER_DOUBLE: lambda: p.double_value,
            ParameterType.PARAMETER_STRING: lambda: p.string_value,
            ParameterType.PARAMETER_DOUBLE_ARRAY: lambda: list(p.double_array_value),
            ParameterType.PARAMETER_INTEGER_ARRAY: lambda: list(p.integer_array_value),
            ParameterType.PARAMETER_STRING_ARRAY: lambda: list(p.string_array_value),
            }.get(p.type, lambda: None)()


class Runner(Node):

    def __init__(self):
        super().__init__('follow_delay_run')
        self._lock = threading.Lock()
        self._position = None
        self._frame = 'base'
        self._publisher = self.create_publisher(Odometry, analysis.TARGET, 10)
        self.create_timer(0.01, self._publish)
        self._joints = ActionClient(self, MoveToJoints, '/motion/move_to_joints')
        self._follow = ActionClient(self, Follow, '/motion/follow')
        self._goal = None
        self._result = None
        self.distance = float('inf')
        self.statuses = Counter()

    # -- target ---------------------------------------------------------------------------

    def set_target(self, position):
        with self._lock:
            self._position = list(position)

    def _publish(self):
        with self._lock:
            position = self._position
        now = self.get_clock().now()
        if position is None or now.nanoseconds == 0:  # sim clock not received yet
            return
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self._frame
        msg.child_frame_id = 'delay_target'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = position
        msg.pose.pose.orientation.w = 1.0
        self._publisher.publish(msg)

    # -- time -----------------------------------------------------------------------------

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, seconds, while_following=False):
        """Sleep on the node's clock (the simulation's in MuJoCo); abort if Follow ended."""
        end = self.now() + seconds
        wall_end = time.monotonic() + 10.0 * seconds + 10.0
        while self.now() < end:
            if while_following and self._result is not None:
                raise Aborted(f'Follow ended early: {self.follow_outcome()}')
            if time.monotonic() > wall_end:
                raise Aborted('the clock does not advance (simulation paused?)')
            time.sleep(0.002)

    @staticmethod
    def wait(future, timeout, what):
        end = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > end:
                raise Aborted(f'no answer to {what} within {timeout} s')
            time.sleep(0.005)
        return future.result()

    # -- motion server --------------------------------------------------------------------

    def server_parameters(self):
        # A request naming an undeclared parameter is answered with no values at all: ask only
        # for the declared ones.
        lister = self.create_client(ListParameters, f'{SERVER}/list_parameters')
        getter = self.create_client(GetParameters, f'{SERVER}/get_parameters')
        if not (lister.wait_for_service(timeout_sec=10.0) and
                getter.wait_for_service(timeout_sec=5.0)):
            raise Aborted(f'{SERVER} not running')
        declared = set(self.wait(lister.call_async(ListParameters.Request()), 5.0,
                                 'list_parameters').result.names)
        names = [n for n in PARAMS if n in declared]
        reply = self.wait(getter.call_async(GetParameters.Request(names=names)), 5.0,
                          'get_parameters')
        values = dict(zip(names, (value_of(v) for v in reply.values)))
        if 'hardware' not in values:
            raise Aborted(f'{SERVER} has no hardware parameter')
        return {n: values.get(n) for n in PARAMS}

    def wait_for_servers(self):
        for client, name in ((self._joints, 'move_to_joints'), (self._follow, 'follow')):
            if not client.wait_for_server(timeout_sec=10.0):
                raise Aborted(f'/motion/{name} not available')

    def home(self, speed_scaling):
        goal = MoveToJoints.Goal(speed_scaling=speed_scaling)
        goal.joints.positions = HOME
        handle = self.wait(self._joints.send_goal_async(goal), 10.0, 'MoveToJoints')
        if not handle.accepted:
            raise Aborted('MoveToJoints rejected')
        result = self.wait(handle.get_result_async(), 120.0, 'MoveToJoints').result
        if result.outcome.code != 0:
            raise Aborted(f'home failed: {result.outcome.code} {result.outcome.message}')

    def start_follow(self, speed_scaling, offset_z):
        self._result, self.distance, self.statuses = None, float('inf'), Counter()
        goal = Follow.Goal(target_topic=analysis.TARGET, speed_scaling=speed_scaling,
                           orientation_mode=Follow.Goal.ORIENTATION_HOLD)
        goal.offset.z = offset_z
        handle = self.wait(self._follow.send_goal_async(goal, feedback_callback=self._feedback),
                           10.0, 'Follow')
        if not handle.accepted:
            raise Aborted('Follow rejected')
        self._goal = handle
        handle.get_result_async().add_done_callback(self._done)

    def _feedback(self, msg):
        self.distance = msg.feedback.distance
        self.statuses[STATUS.get(msg.feedback.status, str(msg.feedback.status))] += 1

    def _done(self, future):
        self._result = future.result()

    def follow_outcome(self):
        if self._result is None:
            return None
        o = self._result.result.outcome
        return {'code': o.code, 'message': o.message}

    def settle(self):
        """Wait until Follow's distance stayed below SETTLE_DISTANCE for SETTLE_TIME."""
        start = self.now()
        below = None
        while self.now() - start < SETTLE_TIMEOUT:
            self.sleep(0.05, while_following=True)
            if self.distance < SETTLE_DISTANCE:
                below = below if below is not None else self.now()
                if self.now() - below >= SETTLE_TIME:
                    return True
            else:
                below = None
        return False

    def stop_follow(self):
        if self._goal is None:
            return self.follow_outcome()
        goal, self._goal = self._goal, None
        if self._result is None:
            self.wait(goal.cancel_goal_async(), 10.0, 'cancel Follow')
            end = time.monotonic() + 15.0
            while self._result is None and time.monotonic() < end:
                time.sleep(0.01)
        return self.follow_outcome()


def start_bag(path, topics):
    process = subprocess.Popen(['ros2', 'bag', 'record', '-o', path, *topics],
                               stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                               start_new_session=True)
    time.sleep(3.0)  # discovery; the bag must hear the topics before the goal starts
    if process.poll() is not None:
        raise Aborted(f'ros2 bag record exited ({process.returncode}): does {path} exist?')
    return process


def stop_bag(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20.0)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)


def check_workspace(params, center, axis, amplitudes, offset_z):
    low, high = params.get('follow_workspace_min'), params.get('follow_workspace_max')
    if not low or not high:
        return
    for a in amplitudes:
        for sign in (-1.0, 1.0):
            goal = list(center)
            goal[2] += offset_z
            goal[axis] += sign * a
            if any(g < lo or g > hi for g, lo, hi in zip(goal, low, high)):
                raise Aborted(f'goal {goal} (target + offset) outside the Follow workspace '
                              f'{low} .. {high}: change --center or --amplitudes')


def parse():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('--amplitudes', type=float, nargs='+', default=[0.05], help='m, step sizes')
    p.add_argument('--speed-scalings', type=float, nargs='+', default=[0.2],
                   help='Follow speed_scaling per condition')
    p.add_argument('--steps', type=int, default=8, help='steps per condition (even)')
    p.add_argument('--hold', type=float, default=3.0, help='s per step')
    p.add_argument('--axis', choices=sorted(AXES), default='y')
    p.add_argument('--center', type=float, nargs=3, default=[0.40, 0.0, 0.35],
                   help='target centre in base, m (the goal is offset-z above it)')
    p.add_argument('--offset-z', type=float, default=0.10, help='Follow goal offset z, m')
    p.add_argument('--home-speed-scaling', type=float, default=0.1)
    p.add_argument('--no-home', action='store_true', help='do not home before each condition')
    p.add_argument('--out', default='',
                   help=f'output folder; default {OUT_DEFAULT.format(hardware="<hardware>")}')
    p.add_argument('--label', default='', help='appended to the run folder name')
    p.add_argument('--yes', action='store_true', help='real robot: do not ask before moving')
    args = p.parse_args()
    if args.steps < 2 or args.steps % 2:
        p.error('--steps must be even and >= 2 (each condition ends at the centre)')
    if not all(0.0 < a <= 0.15 for a in args.amplitudes):
        p.error('--amplitudes must be in (0, 0.15] m')
    if not all(0.0 < s <= 1.0 for s in args.speed_scalings):
        p.error('--speed-scalings must be in (0, 1]')
    if args.hold <= 0.0:
        p.error('--hold must be > 0')
    return args


def shaping_profile(params, hardware):
    """Return the Follow shaping profile the motion server uses on this hardware."""
    mujoco_profile = params.get('follow_shaping_profile_mujoco') or ''
    if hardware == 'mujoco' and mujoco_profile:
        return mujoco_profile
    return params.get('follow_shaping_profile')


def run(node, args):
    params = node.server_parameters()
    hardware = params['hardware']
    if hardware not in ('real', 'mujoco'):
        raise Aborted(f'motion server hardware {hardware!r}: Follow runs on real or mujoco only')
    if hardware == 'mujoco':
        node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        end = time.monotonic() + 10.0
        while node.get_clock().now().nanoseconds == 0:
            if time.monotonic() > end:
                raise Aborted('hardware mujoco, but no /clock')
            time.sleep(0.05)
    axis = AXES[args.axis]
    check_workspace(params, args.center, axis, args.amplitudes, args.offset_z)
    node.wait_for_servers()

    conditions = [(a, s) for a in args.amplitudes for s in args.speed_scalings]
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = args.out or os.path.expanduser(OUT_DEFAULT.format(hardware=hardware))
    folder = os.path.join(out, f'{stamp}_{hardware}' + (f'_{args.label}' if args.label else ''))
    print(f"hardware {hardware}, follow_stop_delay {params.get('follow_stop_delay')} s, TCP "
          f"source {params.get('follow_tcp_source')} (profile and Servo settings: once Follow "
          'runs)')
    print(f'{len(conditions)} condition(s) (amplitude m, speed_scaling): {conditions}; '
          f'{args.steps} steps of {args.hold} s along {args.axis} around {args.center}; '
          f'output {folder}')
    if hardware == 'real' and not args.yes:
        if input('The real robot will move. Type yes to start: ').strip() != 'yes':
            raise Aborted('not started')
    os.makedirs(folder)  # parents too: results/<hardware>/follow_delay may not exist yet

    record = {'hardware': hardware, 'profile': None, 'started': stamp, 'label': args.label,
              'args': vars(args), 'motion_server': params, 'conditions': []}
    command, tcp = analysis.COMMAND, analysis.TCP
    center = list(args.center)
    node.set_target(center)
    try:
        for k, (amplitude, speed) in enumerate(conditions, 1):
            print(f'\n== condition {k}/{len(conditions)}: amplitude {amplitude} m, '
                  f'speed_scaling {speed}')
            entry = {'amplitude': amplitude, 'speed_scaling': speed, 'bag': f'bag_{k}'}
            record['conditions'].append(entry)
            bag = None
            try:
                node.set_target(center)
                if not args.no_home:
                    print('home')
                    node.home(args.home_speed_scaling)
                node.start_follow(speed, args.offset_z)
                entry['settled'] = node.settle()
                print('settled' if entry['settled'] else
                      f'not settled within {SETTLE_TIMEOUT} s (distance {node.distance:.4f} m)')
                if record['profile'] is None:
                    # The motion server declares the profile and moveit_servo.* only when it
                    # builds its streamer, on the first Follow goal: read them again now.
                    params = node.server_parameters()
                    record['motion_server'] = params
                    record['profile'] = shaping_profile(params, hardware)
                    command = params.get('moveit_servo.command_out_topic') or analysis.COMMAND
                    tcp = params.get('follow_tcp_pose_topic') or analysis.TCP
                    latency = params.get('moveit_servo.max_expected_latency')
                    print(f"shaping profile {record['profile']}, Servo max_expected_latency "
                          f'{latency} s, command {command}')
                bag = start_bag(os.path.join(folder, entry['bag']),
                                [analysis.TARGET, command, analysis.STATE, tcp])
                node.statuses.clear()
                for n in range(1, args.steps + 1):
                    position = list(center)
                    position[axis] += PATTERN[n % len(PATTERN)] * amplitude
                    node.set_target(position)
                    print(f'step {n}/{args.steps}: {[round(v, 3) for v in position]}')
                    node.sleep(args.hold, while_following=True)
                entry['follow_status_counts'] = dict(node.statuses)
            finally:
                entry['outcome'] = node.stop_follow()
                stop_bag(bag)
            try:
                entry['analysis'] = analysis.analyze(os.path.join(folder, entry['bag']),
                                                     command=command, tcp=tcp)
                analysis.print_report(entry['analysis'])
            except RuntimeError as e:
                entry['analysis_error'] = str(e)
                print(f'analysis failed: {e}')
            write(folder, record)
    except BaseException as e:
        record['aborted'] = str(e) or type(e).__name__
        raise
    finally:
        write(folder, record)
        print(f'\nrun written to {os.path.join(folder, "run.json")}')


def write(folder, record):
    with open(os.path.join(folder, 'run.json'), 'w') as f:
        json.dump(record, f, indent=1)


def main():
    args = parse()
    # Python's own Ctrl+C (KeyboardInterrupt): rclpy's handler would shut the context down
    # before the cleanup could cancel Follow.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Runner()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    code = 0
    try:
        run(node, args)
    except Aborted as e:
        print(f'aborted: {e}', file=sys.stderr)
        code = 1
    except KeyboardInterrupt:
        print('interrupted', file=sys.stderr)
        code = 130
    finally:
        try:
            node.stop_follow()
        except Aborted:
            pass
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
