#!/usr/bin/env python3
"""
Drive one adaptive handover in the simulation (handover_demo.launch.py starts it).

Moves the arm home, starts Follow on the handover target (offset, orientation mode), starts the
scenario hand (/hand_mjc/start) and, when the release signal arrives (/handover/release, from
handover_settled or published by hand), ends the Follow goal: the end of the handover. With
repeat > 1 it does it again (the hand restarts its scenario). The success detector re-arms by
itself once gripper and hand are apart, so the driver does not reset it.

Times of the handover (release after the scenario start, the tail after the scenario's end) are
on the node clock, the one clock of the launch (simulation time with use_sim_time). The waits
for servers at start-up are on the wall clock: they bound how long a person waits.
"""
import time

from fer_interfaces.action import Follow, MoveToJoints
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty, Header, String

HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]
MODES = {'hold': 0, 'full': 1}


class HandoverDemo(Node):
    """One handover after another, as the demo shows them."""

    def __init__(self):
        super().__init__('handover_demo')
        self.offset_z = self.declare_parameter('offset_z', 0.10).value
        self.mode = MODES[self.declare_parameter('orientation_mode', 'hold').value]
        self.speed_scaling = self.declare_parameter('speed_scaling', 1.0).value
        self.repeat = int(self.declare_parameter('repeat', 1).value)
        self.end_on_release = self.declare_parameter('end_on_release', True).value
        self.tail = self.declare_parameter('tail', 2.0).value
        self.release = None
        self.scenario_end = None
        self.create_subscription(Header, '/handover/release', self.on_release, 10)
        self.create_subscription(String, '/hand_mjc/event', self.on_event, 50)
        self.start_pub = self.create_publisher(Empty, '/hand_mjc/start', 10)
        self.follow = ActionClient(self, Follow, '/motion/follow')
        self.home = ActionClient(self, MoveToJoints, '/motion/move_to_joints')

    def now(self):
        """Node clock in s (simulation time with use_sim_time)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def on_release(self, msg):
        if self.release is None:
            self.release = (self.now(), msg.frame_id)

    def on_event(self, msg):
        if '"end"' in msg.data:
            self.scenario_end = self.now()

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result()

    def send(self, client, goal, what, timeout=120.0):
        """Send until accepted: the motion server offers its actions before it is ready."""
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < timeout:
            handle = self.wait(client.send_goal_async(goal), 30)
            if handle is not None and handle.accepted:
                return handle
            if time.monotonic() - t0 < 2.5:
                self.get_logger().info(
                    f'{what} goal not accepted yet, retrying until the server is ready')
            t1 = time.monotonic()
            while time.monotonic() - t1 < 2.0:
                rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def run_once(self, k):
        self.get_logger().info(f'handover {k}: moving home')
        goal = MoveToJoints.Goal(speed_scaling=0.3)
        goal.joints.positions = HOME
        t_home = time.monotonic()
        while True:
            handle = self.send(self.home, goal, 'home')
            if handle is None:
                self.get_logger().error('home goal not accepted within 120 s')
                return
            res = self.wait(handle.get_result_async(), 60)
            outcome = res.result.outcome if res is not None else None
            code = outcome.code if outcome else None
            message = outcome.message if outcome and outcome.message else 'reached'
            self.get_logger().info(f'handover {k}: home {message} (code {code})')
            # Right after start-up the motion server can answer before its own clients (world
            # model, move_group) are up: try again for up to 60 s, then follow from where it is.
            if code == 0 or time.monotonic() - t_home > 60.0:
                break
            self.get_logger().info(f'handover {k}: home failed, retrying in 2 s')
            t1 = time.monotonic()
            while time.monotonic() - t1 < 2.0:
                rclpy.spin_once(self, timeout_sec=0.1)
        self.release, self.scenario_end = None, None
        goal = Follow.Goal(target_topic='/handover_target/odometry',
                           speed_scaling=self.speed_scaling,
                           orientation_mode=self.mode)
        goal.offset.z = self.offset_z
        t_follow = time.monotonic()
        while True:
            handle = self.send(self.follow, goal, 'Follow', timeout=30.0)
            if handle is None:
                self.get_logger().error('Follow goal not accepted')
                return
            result = handle.get_result_async()
            t0 = time.monotonic()
            while time.monotonic() - t0 < 1.0 and not result.done():
                rclpy.spin_once(self, timeout_sec=0.05)
            if not result.done():
                break
            # Ended before the hand started (right after start-up the motion server may not have
            # the gripper's TF yet): send it again for up to 10 s.
            outcome = result.result().result.outcome
            self.get_logger().info(
                f'handover {k}: Follow ended before the start ({outcome.message}), retrying')
            if time.monotonic() - t_follow > 10.0:
                self.get_logger().error(f'handover {k}: Follow keeps failing, giving up')
                return
            t1 = time.monotonic()
            while time.monotonic() - t1 < 1.0:
                rclpy.spin_once(self, timeout_sec=0.1)
        self.start_pub.publish(Empty())
        t_start = self.now()
        self.get_logger().info(f'handover {k}: following the hand (scenario started)')
        cancelled = False
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.release is not None and self.end_on_release and not cancelled:
                self.get_logger().info(
                    f'handover {k}: release signal ({self.release[1]}) '
                    f'{self.release[0] - t_start:.2f} s after the scenario start: ending Follow')
                handle.cancel_goal_async()
                cancelled = True
            if self.scenario_end is not None and self.now() - self.scenario_end > self.tail:
                handle.cancel_goal_async()
                break
        self.wait(result, 10)
        outcome = result.result().result.outcome if result.done() else None
        self.get_logger().info(
            f'handover {k}: Follow ended ({outcome.message if outcome else "cancel pending"})')
        while self.scenario_end is None or self.now() - self.scenario_end < self.tail:
            rclpy.spin_once(self, timeout_sec=0.05)

    def run(self):
        sim = self.get_parameter('use_sim_time').value
        clock = 'simulation, /clock' if sim else 'wall'
        self.get_logger().info(f'waiting for the motion server and the hand (clock: {clock})')
        self.follow.wait_for_server()
        self.home.wait_for_server()
        for k in range(1, self.repeat + 1):
            self.run_once(k)
        self.get_logger().info('done')


def main():
    rclpy.init()
    node = HandoverDemo()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
