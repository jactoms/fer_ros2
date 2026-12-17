#ifndef FER_MOVEIT__CORE__FOLLOW_LAW_HPP_
#define FER_MOVEIT__CORE__FOLLOW_LAW_HPP_

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <deque>
#include <optional>
#include <vector>

namespace fer_moveit
{

/// \brief Gains and limits of the follow law.
struct FollowGains
{
  double gain{2.0};                ///< 1/s, position error -> TCP velocity
  double max_speed{0.0};           ///< m/s, cap of the TCP speed; 0 = no cap
  double rotation_gain{2.0};       ///< 1/s, orientation error -> TCP angular velocity
  double max_rotation_speed{0.0};  ///< rad/s, cap of the TCP angular speed; 0 = no cap
  /// m/s², 0 = off. Brake-aware correction: the speed towards the goal (on top of the goal's
  /// own velocity) is at most what can be braked to zero at this deceleration before arriving,
  /// sqrt(2 a d). Near the goal it is gain * d as without it (see approach_speed()).
  double approach_acceleration{0.0};
  /// m/s², 0 = off. Stop-safe: the whole command towards the goal (feed-forward included) is
  /// at most the speed from which the TCP can still stop before the goal's current position,
  /// with stop_delay of reaction counted (stoppable_speed()). The approach_acceleration above
  /// limits only the correction; a goal that moves and stops (a hand ending its move) can then
  /// still be overshot because the fed-forward velocity arrives late.
  double stop_acceleration{0.0};
  double stop_rotation_acceleration{0.0};  ///< rad/s², the same for the orientation; 0 = off
  double stop_delay{0.0};                  ///< s, reaction delay counted in the stopping distance
  /// m, 0 = off. Feed-forward only for a goal the TCP is behind (feedforward_weight()): with
  /// the TCP ahead of the goal along the goal's direction of motion, copying the goal's
  /// velocity carries the TCP further away from where the goal is heading (a hand that comes
  /// from the side and passes the TCP: R7, 15 cm past in MuJoCo). The goal velocity is scaled
  /// down to 0 over this much lead; the correction towards the goal stays.
  double ahead_band{0.0};
  /// m/s, the rule fades in over goal speeds 0 .. this (a still goal has no direction).
  double ahead_min_speed{0.05};
};

/// \brief Largest speed from which a TCP that reacts after \p delay and then brakes at
/// \p acceleration stops within \p distance: v * delay + v² / (2 a) = distance.
/// \return +infinity for acceleration <= 0 (no limit); 0 for distance <= 0.
double stoppable_speed(double distance, double acceleration, double delay);

/// \brief Speed towards the goal for a distance \p distance (m) to it.
///
/// approach_acceleration 0: gain * d. Otherwise gain * d up to d0 = a / gain², above that
/// sqrt(2 a (d - d0 / 2)): continuous and with a continuous slope at d0, and never faster than
/// a TCP can brake from at deceleration a before it reaches the goal. A plain proportional law
/// with an acceleration-limited arm commands speeds the arm cannot brake from in time; it
/// overshoots and swings around a moving goal (seen in the speed-cap tests). This is the
/// "square-root controller" of acceleration-limited position loops.
double approach_speed(double distance, const FollowGains & gains);

/// \brief Axis-aligned box (base frame) the follow goal is kept in.
struct Workspace
{
  Eigen::Vector3d min;
  Eigen::Vector3d max;
  /// Optional reach limit: the point must also lie within `reach_radius` of `reach_center` (the
  /// arm's reachable space with the gripper down is a dome, not a box: a larger box needs it).
  /// reach_radius <= 0: no limit (the box alone).
  Eigen::Vector3d reach_center{Eigen::Vector3d::Zero()};
  double reach_radius{0.0};

  /// \throw std::invalid_argument unless both have 3 values and min < max on every axis.
  static Workspace from(const std::vector<double> & min, const std::vector<double> & max);
  /// \brief The box plus a reach sphere (\p radius <= 0: none).
  /// \throw std::invalid_argument as above, or if \p center does not have 3 values.
  static Workspace from(
    const std::vector<double> & min, const std::vector<double> & max,
    const std::vector<double> & center, double radius);

  /// \brief True if \p point is inside the box or on its wall (and within the reach sphere).
  bool contains(const Eigen::Vector3d & point) const;
};

/// \brief How the TCP orientation follows the target's (Follow.action `orientation_mode`).
enum class OrientationMode
{
  HOLD,  ///< the TCP keeps its start orientation; the target's turning is ignored
  FULL,  ///< the TCP turns as the target turns from its start orientation
};

/// \brief TCP goal pose (base frame) for the target pose \p target.
///
/// \p target_start and \p tcp_start are the orientations of the target and the TCP at goal
/// start; \p offset is the TCP position in the target frame (its orientation is not used).
/// HOLD: position target + target_start * offset, orientation tcp_start. The target's turning
///       changes nothing: neither the TCP orientation nor where the offset points.
/// FULL: position target + R * offset, orientation R * target_startᵀ * tcp_start (R the target's
///       orientation now): the TCP turns as the target has turned since the start, and the
///       offset turns with it.
/// Both give the same pose at goal start, so a goal never starts with a turn of the TCP, and
/// FULL needs no particular target or offset orientation.
Eigen::Isometry3d follow_goal(
  const Eigen::Isometry3d & target, const Eigen::Matrix3d & target_start,
  const Eigen::Isometry3d & offset, const Eigen::Matrix3d & tcp_start, OrientationMode mode);

/// \brief Weight (0..1) of the goal velocity fed forward to the TCP at \p tcp for a goal at
/// \p goal moving at \p goal_velocity.
///
/// With a = (tcp - goal) . v / |v| the TCP's lead on the goal along its direction of motion:
/// 1 for a <= 0 (the TCP is behind or level: unchanged law), 1 - a / ahead_band up to
/// ahead_band, 0 beyond (the goal comes towards the TCP: wait for it instead of running ahead).
/// Faded in over goal speeds 0 .. ahead_min_speed; 1 if ahead_band <= 0 (off).
double feedforward_weight(
  const Eigen::Vector3d & tcp, const Eigen::Vector3d & goal, const Eigen::Vector3d & goal_velocity,
  const FollowGains & gains);

/// \brief TCP velocity (base frame) that brings \p tcp to \p goal while the goal moves.
///
/// linear  = goal_velocity + approach_speed(|goal - tcp|) * direction to the goal, capped at
///           max_speed if > 0 (approach_speed = gain * |goal - tcp| unless
///           approach_acceleration > 0);
/// angular = goal_angular_velocity + rotation_gain * (rotation from tcp to goal as
///           axis * angle), capped at max_rotation_speed if > 0.
/// The feedforwards goal_velocity and goal_angular_velocity keep the TCP up with a moving and
/// turning goal instead of trailing it; goal_velocity is weighted by feedforward_weight(). With
/// stop_acceleration (stop_rotation_acceleration) > 0 the component towards the goal (about the
/// error axis) is then cut to stoppable_speed() of the distance (angle), so the TCP can always
/// stop before the goal's current pose.
/// \param braking if not null: set to whether that stop-safe cut lowered the linear or the
///                angular command in this call (Follow's BRAKING status).
/// \return linear (m/s) then angular (rad/s).
Eigen::Matrix<double, 6, 1> follow_twist(
  const Eigen::Isometry3d & tcp, const Eigen::Isometry3d & goal,
  const Eigen::Vector3d & goal_velocity, const FollowGains & gains,
  const Eigen::Vector3d & goal_angular_velocity = Eigen::Vector3d::Zero(),
  bool * braking = nullptr);

/// \brief Joint velocity that turns the arm towards a rest posture without moving the TCP.
///
/// -gain * N * (q - rest), capped at max_speed (norm, rad/s); N = I - J⁺J projects onto the null
/// space of the 6 x n Jacobian \p jacobian, so to first order the end effector does not move. On
/// the 7-joint arm that is the elbow's swivel around the shoulder-wrist line. A Cartesian stream
/// (Servo: pseudo-inverse) leaves it free, and it drifts a little with every cycle of a periodic
/// motion (pseudo-inverse control is not cyclic) until the arm runs into a singular posture.
/// \return zero if \p gain is 0; one value per joint.
Eigen::VectorXd posture_velocity(
  const Eigen::MatrixXd & jacobian, const Eigen::VectorXd & q, const Eigen::VectorXd & rest,
  double gain, double max_speed);

/// \brief How much of the target velocity is fed forward when the target's samples get old.
///
/// A tracker that stops sending (dropout, crash) leaves the last velocity estimate behind; fed
/// forward until target_timeout, it carries the TCP past the last known target position. The
/// weight is 1 while the newest sample is at most `hold` old, then falls linearly to 0 over
/// `fade`. Set `hold` above the tracker's sample period plus its jitter.
struct VelocityFade
{
  double hold{0.05};  ///< s, full feedforward up to this sample age
  double fade{0.05};  ///< s, then down to 0 over this; 0 = cut at `hold`

  /// \throw std::invalid_argument unless hold and fade are >= 0.
  void validate() const;

  /// \brief Feedforward weight in [0, 1] for a newest sample \p age seconds old.
  double weight(double age) const;
};

/// \brief Limits of StallDetector.
struct StallLimits
{
  double window{0.5};      ///< s, the motion is judged over this
  double min_speed{0.03};  ///< m/s, slower net commands are not judged (TCP about on target)
  double min_ratio{0.2};   ///< progress below this fraction of the command = stalled
  double timeout{1.5};     ///< s, stalled this long without a break = update() true

  /// \throw std::invalid_argument unless window, min_speed and timeout are > 0 and min_ratio
  /// is in (0, 1).
  void validate() const;
};

/// \brief Whether the TCP moves as fast as it is commanded to.
///
/// Catches an arm that is commanded but does not follow, whatever the reason: Servo slowing
/// towards a singularity without ever reporting a halt, a collision or a joint limit slowing it
/// down, a controller that ignores the commands. Judges the linear motion only.
///
/// Over the last `window` seconds: the commanded displacement is the sum of the commanded
/// velocities times their cycle time (a vector), the progress the TCP displacement along it.
/// Both divided by the time give the commanded speed and the measured speed. A cycle is
/// stalled if the commanded speed is at least min_speed and the measured speed below min_ratio
/// of it. Net displacements, not mean speeds: a command that goes back and forth (a waving or
/// trembling hand) nets out to about nothing and is not judged, whereas a TCP that does follow
/// it would show about no net displacement either.
class StallDetector
{
public:
  /// \throw std::invalid_argument for invalid \p limits.
  explicit StallDetector(const StallLimits & limits);

  /// \brief Add one cycle: time \p t (s), commanded TCP velocity (m/s), measured TCP position.
  /// \return true once the cycles have been stalled for limits.timeout without a break.
  bool update(double t, const Eigen::Vector3d & commanded_velocity, const Eigen::Vector3d & tcp);

  /// \brief Net commanded speed over the window (m/s); 0 until the window is full.
  double commanded_speed() const { return commanded_; }
  /// \brief TCP speed along the commanded direction over the window (m/s, negative: away from
  /// it); 0 until the window is full or while the command nets out to zero.
  double measured_speed() const { return measured_; }

  /// \brief Forget all cycles.
  void reset();

private:
  struct Sample
  {
    double t;
    Eigen::Vector3d commanded_velocity;
    Eigen::Vector3d tcp;
  };

  StallLimits limits_;
  std::deque<Sample> samples_;
  std::optional<double> stalled_since_;
  double commanded_{0.0};
  double measured_{0.0};
};

/// \brief Limits of PoseFreshness.
struct FreshnessLimits
{
  double timeout{0.1};  ///< s, a pose older than this is stale; 0 = off (every pose is fresh)
  double resume{0.3};   ///< s, the command is ramped back in over this after a stale spell
  double lost{5.0};     ///< s, stale this long without a break = lost

  /// \throw std::invalid_argument unless timeout and resume are >= 0 and lost > timeout.
  void validate() const;
};

/// \brief Age (s) of a pose stamped \p stamp at time \p now: 0 for stamp 0 (a static transform,
/// always current) and for a stamp ahead of now.
double pose_age(double now, double stamp);

/// \brief Whether the TCP pose the follow law steers by is recent enough, and how much of the
/// command to send.
///
/// The TCP pose comes from TF, published by another node. A lookup of the latest transform
/// returns the newest pose the listener has, however old, without an error: a lost DDS sample is
/// resent only with the writer's next heartbeat (Fast DDS default: 3 s), and until then the pose
/// stands still while the arm moves. A follow law on that pose keeps commanding the arm towards
/// a goal it has already passed. Stale: age > timeout; the caller brakes and holds. Fresh again
/// only once age <= timeout / 2 (hysteresis: an age that hovers about the limit does not switch
/// between braking and moving every cycle); the command then ramps back from 0 to 1 over
/// `resume`, so the arm does not correct the whole gap of the stale spell at once.
class PoseFreshness
{
public:
  /// \throw std::invalid_argument for invalid \p limits.
  explicit PoseFreshness(const FreshnessLimits & limits);

  /// \brief One cycle at time \p t (s) with a pose \p age seconds old.
  /// \return the command weight: 0 while stale, then rising linearly to 1 over `resume`, else 1.
  double update(double t, double age);

  bool stale() const { return stale_since_.has_value(); }
  /// \brief s the current stale spell has lasted at the last update (0 while fresh).
  double stale_for() const { return stale_for_; }
  /// \brief Stale for at least `lost` without a break.
  bool lost() const { return stale() && stale_for_ >= limits_.lost; }

private:
  FreshnessLimits limits_;
  std::optional<double> stale_since_;
  std::optional<double> fresh_since_;  ///< end of the last stale spell, while still ramping
  double stale_for_{0.0};
};

}  // namespace fer_moveit

#endif  // FER_MOVEIT__CORE__FOLLOW_LAW_HPP_
