#pragma once

namespace fer_handover
{

/// \brief Age in s at \p now of a pose stamped \p stamp.
///
/// 0 for stamp 0: a lookup at the latest time through static transforms only is stamped 0, and
/// such a pose is always current. 0 as well for a stamp ahead of \p now.
double pose_age(double now, double stamp);

/// \brief Age check of a pose read from TF, with hysteresis.
///
/// The latest pose a TF listener holds can be old without any error: a lost /tf sample is resent
/// only with the writer's next DDS heartbeat (Fast DDS: 3 s), and a lookup at the latest time
/// returns the old pose meanwhile. Stale above `timeout`; fresh again only once the pose is at
/// most `timeout` / 2 old, so a pose near the limit does not switch on every reading.
/// timeout 0 = off: never stale.
class PoseAgeCheck
{
public:
  /// \throws std::invalid_argument unless timeout >= 0.
  explicit PoseAgeCheck(double timeout);

  /// \brief One reading of the pose's age in s; true while the pose is stale.
  bool update(double age);

  bool stale() const { return stale_; }
  /// \brief True when the last update() changed stale().
  bool changed() const { return changed_; }
  bool enabled() const { return timeout_ > 0.0; }
  double timeout() const { return timeout_; }

private:
  double timeout_;
  bool stale_{false};
  bool changed_{false};
};

}  // namespace fer_handover
