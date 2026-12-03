#ifndef FER_HANDOVER__CORE__REACH_PREDICTOR_HPP_
#define FER_HANDOVER__CORE__REACH_PREDICTOR_HPP_

#include <Eigen/Dense>
#include <deque>
#include <utility>

namespace fer_handover
{

/// \brief Settings of ReachPredictor. Speeds in m/s, times in s, distances in m.
struct ReachSettings
{
  /// Speeds are measured from positions over this window (the filtered velocity is too noisy
  /// at rest: 0.06 m/s median with 1 mm tracker noise).
  double speed_window{0.1};
  double onset_speed{0.15};    ///< a reach begins when the hand is faster than this
  double stop_speed{0.05};     ///< ... and ends when it stays slower than this ...
  double stop_hold{0.2};       ///< ... for this long
  double min_duration{0.3};    ///< shortest reach duration T tried in the fit
  double max_duration{2.5};    ///< longest
  double sample_period{0.02};  ///< samples kept for the fit (50 Hz)
  double fit_period{0.05};     ///< the fit runs at most this often (20 Hz)
  double min_progress{0.5};    ///< no prediction before this fraction of the reach ...
  double full_progress{0.75};  ///< ... full confidence from this fraction on
  double max_residual{0.05};   ///< relative RMS residual (of the reach length) for a valid fit
  double max_distance{1.0};    ///< a predicted reach longer than this is rejected

  /// \throw std::invalid_argument for a value out of range.
  void validate() const;
};

/// \brief The predicted end of the ongoing reach.
struct ReachPrediction
{
  bool valid{false};
  Eigen::Vector3d endpoint{Eigen::Vector3d::Zero()};  ///< where the hand is predicted to stop
  double confidence{0.0};  ///< 0 .. 1 (progress ramp; 0 for an invalid fit)
  double progress{0.0};    ///< fraction of the reach done, by the fit
  double duration{0.0};    ///< fitted reach duration T, s
  double residual{0.0};    ///< relative RMS residual of the fit
};

/// \brief Predicts where a reach ends by fitting a minimum-jerk movement to it.
///
/// A reach is the stretch from the hand exceeding `onset_speed` until it stays below `stop_speed`
/// for `stop_hold`, both measured from positions over `speed_window` (robust to velocity noise). Once the hand is past its peak speed, the displacement along the reach
/// direction (start of the reach -> current position) is fitted with s(t) = D (m(tau) - m(tau_c)),
/// m(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = (t - t0) / T, by a grid over the duration T and
/// the movement start t0 (the onset threshold is crossed after the movement began), with D in
/// closed form. Minimum-jerk reaches are the classic model of point-to-point hand movement (Flash
/// & Hogan 1985); handover reaches are close to it (Patwardhan et al. 2026), though not exactly
/// (Chan et al. 2021). Predicting the meeting point from the reach's own kinematics is what
/// Lockwood et al. 2022 and Simmering et al. 2019 do for handovers. The prediction counts only
/// past `min_progress` of the fitted reach, with a confidence ramp to `full_progress`, and only
/// with a small residual (a reach changed in flight fits badly and is not predicted), only if the
/// fitted movement reproduces the speed measured now, and only if two fits in a row agree on the
/// end within 2 cm (wrong fits of noisy data fail these checks).
class ReachPredictor
{
public:
  /// \throw std::invalid_argument for invalid \p settings.
  explicit ReachPredictor(const ReachSettings & settings);

  /// \brief One sample of the estimated hand position at time \p t (increasing).
  ReachPrediction update(double t, const Eigen::Vector3d & position);

  /// \brief True while a reach is in progress.
  bool active() const { return active_; }

  /// \brief Where the current (or last) reach began: the start of the speed window at its onset.
  const Eigen::Vector3d & onset_position() const { return onset_p_; }

  void reset();

  const ReachSettings & settings() const { return s_; }

private:
  void fit(double t, const Eigen::Vector3d & position, double speed);

  ReachSettings s_;
  bool active_{false};
  double onset_t_{0.0};
  Eigen::Vector3d onset_p_{Eigen::Vector3d::Zero()};
  double peak_speed_{0.0};
  double slow_time_{0.0};
  double last_t_{0.0};
  double last_sample_t_{0.0};
  double last_fit_t_{0.0};
  bool started_{false};
  std::deque<std::pair<double, Eigen::Vector3d>> buffer_;  ///< recent samples, sample_period apart
  ReachPrediction last_;
  Eigen::Vector3d previous_endpoint_{Eigen::Vector3d::Zero()};
  bool have_previous_{false};
};

/// \brief Minimum-jerk position profile m(tau) on [0, 1] (clamped outside).
double minimum_jerk(double tau);

}  // namespace fer_handover

#endif  // FER_HANDOVER__CORE__REACH_PREDICTOR_HPP_
