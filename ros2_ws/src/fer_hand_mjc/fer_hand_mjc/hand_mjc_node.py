"""
The simulation: a MuJoCo world with a scripted human hand, connected to ROS 2.

The hand (mocap body `body_name`) moves by `motion`: static / sine / random (motions.py, smoke
tests), or scenario: a literature-based scenario file resolved with `seed` (fer_hand_mjc/scenario,
scenarios/*.yaml). A scenario starts at t = 0 when /hand_mjc/start arrives (or at once with
autostart); until then the hand rests at the scenario's rest point. Each start restarts it.

Publishes, at publish_rate_hz:
  - /hand_mjc/position         geometry_msgs/PointStamped: hand position read back from MuJoCo
  - /hand_mjc/pose             geometry_msgs/PoseWithCovarianceStamped: the hand pose as a
                               tracker measurement (frame_id; covariance 0: exact), what the
                               estimator and the fault injector read
  - /hand_mjc/marker           visualization_msgs/Marker (10 Hz): the hand with its MuJoCo
                               shape (one marker per geom), locked to its TF frame so RViz
                               draws it where TF is
  - TF                         <frame_id> -> <body_name>: position and orientation (6-D)
  Scenario mode only, for analysis (the robot side never reads them):
  - /hand_mjc/twist            geometry_msgs/TwistStamped: true hand velocity and angular
                               velocity (world frame; analytic)
  - /hand_mjc/event            std_msgs/String: JSON per scenario event (phase changes,
                               perturbations, start, end) with scenario time and ROS stamp
  - /hand_mjc/scenario         std_msgs/String (transient local): the resolved scenario, JSON
Subscribes:
  - /hand_mjc/target           geometry_msgs/PointStamped: moves the hand there; overrides
                               `motion` from then on
  - /hand_mjc/start            std_msgs/Empty (scenario mode): t = 0 of the scenario

One clock: the hand runs on the node's ROS clock, as every other node. With use_sim_time:=true
(the robot in MuJoCo) that is the robot simulation's /clock: the hand moves, and its messages are
stamped, in simulation time, so a slower or faster simulation slows or speeds the hand with it.
Without use_sim_time it is wall time. Until the first /clock message the hand waits at rest.
With viewer:=true the MuJoCo passive viewer shows the scene; closing it leaves the simulation
running.

backend: mujoco (default) or kinematic (kinematic_sim.py: no MuJoCo, no viewer; the same scene
file, clock, timestep and motion, the pose set directly; for a computer without MuJoCo, e.g. the
Orin).
MuJoCo is imported only with backend mujoco.
"""
from __future__ import annotations

from fer_hand_mjc.motions import HandMotion
from fer_hand_mjc.node_main import run_node
from fer_hand_mjc.paths import share_path
from fer_hand_mjc.scenario.loader import resolve
from geometry_msgs.msg import (PointStamped, PoseWithCovarianceStamped, TransformStamped,
                               TwistStamped)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Empty, String
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker

MARKER_HZ = 10.0  # markers are frame-locked; they only need a slow refresh


class HandMjc:
    """Steps the MuJoCo scene, moves the hand, publishes it."""

    def __init__(self, node: Node) -> None:
        self._node = node
        p = node.declare_parameter
        p('model_path', '')
        p('body_name', 'hand')
        p('frame_id', 'world')
        p('publish_rate_hz', 100.0)
        p('viewer', True)
        p('motion', 'sine')
        p('start_position', [0.45, 0.0, 0.35])
        p('sine_amplitude', [0.1, 0.25, 0.04])
        p('sine_frequency', 0.08)
        p('sine_rotation_amplitude', [0.0, 0.0, 0.0])
        p('random_range', [0.1, 0.25, 0.04])
        p('random_speed', 0.1)
        p('random_seed', 0)
        p('random_center', node.get_parameter('start_position').value)
        p('random_keepout_radius', 0.0)
        p('scenario_file', '')
        p('seed', 0)
        p('autostart', True)
        p('backend', 'mujoco')

        g = lambda name: node.get_parameter(name).value  # noqa: E731
        self._frame = g('frame_id')
        self._body_name = g('body_name')
        self._scenario = None  # motion source in scenario mode
        self._motion = None
        if g('motion') == 'scenario':
            if not g('scenario_file'):
                raise ValueError("motion 'scenario' needs scenario_file")
            self._resolved = resolve(g('scenario_file'), g('seed'))
            self._scenario = self._resolved.source()
        else:
            self._motion = HandMotion(
                motion=g('motion'),
                start=g('start_position'),
                sine_amplitude=g('sine_amplitude'),
                sine_frequency=g('sine_frequency'),
                random_range=g('random_range'),
                random_speed=g('random_speed'),
                random_seed=g('random_seed'),
                random_center=g('random_center'),
                random_keepout_radius=g('random_keepout_radius'),
                sine_rotation_amplitude=g('sine_rotation_amplitude'),
            )
        self._t0 = None  # simulation time of the scenario's t = 0 (None: not started)
        self._last_event_t = 0.0
        rate_hz = g('publish_rate_hz')
        if rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')

        model_path = g('model_path') or share_path('models', 'hand_scene.xml')
        backend = g('backend')
        if backend == 'mujoco':
            from fer_hand_mjc.mjc_sim import RealTimeSim as Sim
        elif backend == 'kinematic':
            from fer_hand_mjc.kinematic_sim import KinematicSim as Sim
            node.get_logger().warning(
                'NON-DEFAULT (backend kinematic): no MuJoCo and no viewer; the hand pose is set '
                'directly from the motion (same scene file, clock, timestep and motion)')
        else:
            raise ValueError(f"backend must be 'mujoco' or 'kinematic', not '{backend}'")
        self._sim = Sim(model_path, self._set_mocap,
                        now=lambda: node.get_clock().now().nanoseconds * 1e-9)
        self._body_id, self._mocap_id = self._sim.mocap_body(self._body_name)
        self._target = None
        self._set_mocap()

        self._position_pub = node.create_publisher(PointStamped, '/hand_mjc/position', 10)
        self._pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/hand_mjc/pose', 50)
        self._marker_pub = node.create_publisher(Marker, '/hand_mjc/marker', 10)
        self._tf = TransformBroadcaster(node)
        node.create_subscription(PointStamped, '/hand_mjc/target', self._on_target, 10)
        if self._scenario is not None:
            self._twist_pub = node.create_publisher(TwistStamped, '/hand_mjc/twist', 10)
            self._event_pub = node.create_publisher(String, '/hand_mjc/event', 50)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_publisher(String, '/hand_mjc/scenario', latched).publish(
                String(data=self._resolved.to_json()))
            node.create_subscription(Empty, '/hand_mjc/start', self._on_start, 10)

        self._marker_every = max(1, round(rate_hz / MARKER_HZ))
        self._ticks = 0

        self._sim.start(g('viewer'), node.get_logger())
        node.create_timer(1.0 / rate_hz, self._tick)
        if self._scenario is not None:
            r = self._resolved
            motion = (f"scenario '{r.name}' (class {r.cls}, seed {r.seed}, attempt {r.attempt}, "
                      f'{self._scenario.end_time:.1f} s)')
            if g('autostart'):
                self._start(0.0)
            else:
                motion += ', waiting for /hand_mjc/start'
        else:
            motion = f"motion '{self._motion.motion}'"
        node.get_logger().info(
            f"hand_mjc: {model_path} ({backend}), body '{self._body_name}', {motion}, "
            f'{rate_hz:.0f} Hz on /hand_mjc/position')

    def close(self) -> None:
        """Close the viewer."""
        self._sim.close()

    def _on_target(self, msg: PointStamped) -> None:
        self._target = [msg.point.x, msg.point.y, msg.point.z]

    def _on_start(self, _msg: Empty) -> None:
        self._start(self._sim.data.time)

    def _start(self, sim_time: float) -> None:
        """Start (or restart) the scenario: its t = 0 is now."""
        restart = self._t0 is not None
        self._t0 = sim_time
        self._last_event_t = -1e-9  # events at t = 0 are published too
        self._node.get_logger().info(
            f"hand_mjc: scenario '{self._resolved.name}' {'re' if restart else ''}started")

    def _scenario_time(self) -> float:
        """Scenario time now; -1 before the start (the hand rests)."""
        return -1.0 if self._t0 is None else self._sim.data.time - self._t0

    def _set_mocap(self) -> None:
        data = self._sim.data
        orientation = None  # (x, y, z, w); None: keep the current one
        if self._target is not None:
            position = self._target
        elif self._scenario is not None:
            state = self._scenario.sample(self._scenario_time())
            position, orientation = state.position, state.orientation
        else:
            position = self._motion.position(data.time, self._sim.model.opt.timestep)
            orientation = self._motion.orientation(data.time)
        data.mocap_pos[self._mocap_id] = position
        if orientation is not None:
            x, y, z, w = orientation
            data.mocap_quat[self._mocap_id] = [w, x, y, z]  # MuJoCo order

    def _tick(self) -> None:
        self._sim.step()
        self._publish()

    def _publish(self) -> None:
        stamp = self._node.get_clock().now().to_msg()
        self._ticks += 1
        x, y, z = self._sim.position(self._body_id)

        point = PointStamped()
        point.header.stamp = stamp
        point.header.frame_id = self._frame
        point.point.x, point.point.y, point.point.z = x, y, z
        self._position_pub.publish(point)

        tf = TransformStamped()
        tf.header = point.header
        tf.child_frame_id = self._body_name
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.translation.z = z
        r = tf.transform.rotation
        r.x, r.y, r.z, r.w = self._sim.orientation(self._body_id)
        self._tf.sendTransform(tf)

        pose = PoseWithCovarianceStamped()
        pose.header = point.header
        pose.pose.pose.position.x, pose.pose.pose.position.y, pose.pose.pose.position.z = x, y, z
        pose.pose.pose.orientation = r
        self._pose_pub.publish(pose)

        if self._scenario is not None:
            self._publish_scenario(point.header)

        if self._ticks % self._marker_every:
            return
        for i, (kind, extent, rgba, position, orientation) in enumerate(
                self._sim.shapes(self._body_id)):
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self._body_name  # at the hand's TF frame, redrawn with TF
            marker.frame_locked = True
            marker.ns = 'hand_mjc'
            marker.id = i
            marker.type = Marker.CUBE if kind == 'box' else Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = position
            o = marker.pose.orientation
            o.x, o.y, o.z, o.w = orientation
            marker.scale.x, marker.scale.y, marker.scale.z = extent
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
            self._marker_pub.publish(marker)

    def _publish_scenario(self, header) -> None:
        """Publish the true velocity and the events that became due since the last tick."""
        t = self._scenario_time()
        twist = TwistStamped()
        twist.header = header
        if self._target is None and t >= 0.0:
            state = self._scenario.sample(t)
            v = [float(x) for x in state.velocity]
            w = [float(x) for x in state.angular_velocity]
            twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = v
            twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z = w
        self._twist_pub.publish(twist)
        if t < 0.0:
            return
        stamp = header.stamp.sec + header.stamp.nanosec * 1e-9
        for event in self._scenario.events_between(self._last_event_t, t):
            # scenario_time: the scenario's clock at `stamp` (the event itself is at `t`)
            self._event_pub.publish(String(data=event.to_json(
                scenario=self._resolved.name, seed=self._resolved.seed, stamp=stamp,
                scenario_time=t, sim_time=self._sim.data.time)))
        self._last_event_t = t


def main(args: list[str] | None = None) -> None:
    run_node('fer_hand_mjc', HandMjc, args)


if __name__ == '__main__':
    main()
