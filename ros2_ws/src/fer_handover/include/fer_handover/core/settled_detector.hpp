#pragma once

#include <Eigen/Dense>
#include <deque>
#include <utility>

namespace fer_handover
{

/// \brief Settings of SettledDetector. Distances in m, times in s.
struct SettledSettings
{
  double max_distance{0.010};  ///< X: gripper within this of the goal point (hand + offset) ...
  double max_motion{0.015};    ///< ... the hand moved at most this within the last `hold` ...
  double hold{0.30};           ///< T: ... both without a break for this long
  /// Offset of the goal point in the hand frame: the same as the Follow goal's offset.
  Eigen::Vector3d offset{0.0, 0.0, 0.0};
  /// Whether the offset turns with the hand, as in Follow's FULL. false: it keeps its direction in
  /// the reference frame, as in Follow's HOLD for a hand that starts in that frame's orientation.
  bool offset_turns{true};

  /// \throws std::invalid_argument if a value is out of range.
  void validate() const;
};

/// \brief One step's result.
struct Settled
{
  bool settled{false};   ///< the rule holds now (for at least `hold`)
  bool rising{false};    ///< it became true at this sample (the success event)
  double distance{0.0};  ///< m, gripper -> goal point
  double motion{0.0};    ///< m, the hand's largest displacement within the last `hold`
  double streak{0.0};    ///< s the conditions have held without a break
};

/// \brief Reports that the handover has reached its goal ("settled"): the gripper is within
/// `max_distance` of the hand's goal point and the hand is still (moved at most `max_motion`
/// within `hold`), both for `hold` seconds.
///
/// It only reports. Release comes from an injectable black-box signal, so a
/// separate source (auto or manual) turns "settled" into the release signal. Measured to the hand,
/// not to Follow's own target (which is frozen while the hand withdraws), and stillness from
/// positions, not the filtered velocity (its noise at rest is ~0.06 m/s). Defaults from the
/// recorded simulation runs: 10 mm, 15 mm, 0.3 s.
class SettledDetector
{
public:
  explicit SettledDetector(const SettledSettings & settings);

  /// \brief One sample at time \p t (increasing): the hand's position and orientation (filtered)
  /// and the gripper (TCP) position.
  Settled update(
    double t, const Eigen::Vector3d & hand, const Eigen::Quaterniond & hand_orientation,
    const Eigen::Vector3d & gripper);

  void reset();

  /// \brief Another Follow goal's offset (see SettledSettings); starts again (reset()).
  /// \throws std::invalid_argument if \p offset is not finite; nothing changes then.
  void set_offset(const Eigen::Vector3d & offset, bool turns);

  const SettledSettings & settings() const { return s_; }

private:
  SettledSettings s_;
  std::deque<std::pair<double, Eigen::Vector3d>> window_;
  double streak_{0.0};
  double last_t_{0.0};
  bool started_{false};
  bool settled_{false};
};

/// \brief Turns success events into release signals: at most one per handover.
///
/// After a release it stays quiet until the gripper is more than `rearm_distance` from the hand's
/// goal point (the person has taken the object and moved away, or the arm went home for the next
/// handover); then it re-arms by itself, so no reset is needed between handovers. Re-arming on the
/// distance keeps the node independent of the motion server: it needs only the hand and the gripper.
/// rearm_distance 0: never re-arm by itself (only reset()).
class ReleaseLatch
{
public:
  /// \throws std::invalid_argument if \p rearm_distance < 0.
  explicit ReleaseLatch(double rearm_distance);

  /// \brief One detector result; true: send the release signal now.
  bool update(const Settled & settled);

  void reset() { armed_ = true; }
  bool armed() const { return armed_; }

private:
  double rearm_distance_;
  bool armed_{true};
};

}  // namespace fer_handover
