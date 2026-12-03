#include "fer_handover/core/reach_predictor.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace fer_handover
{

namespace
{

void require(bool ok, const std::string & what)
{
  if (!ok)
  {
    throw std::invalid_argument("ReachSettings: " + what);
  }
}

}  // namespace

double minimum_jerk(double tau)
{
  const double x = std::clamp(tau, 0.0, 1.0);
  return x * x * x * (10.0 + x * (-15.0 + 6.0 * x));
}

void ReachSettings::validate() const
{
  require(speed_window > 0.0, "speed_window must be > 0");
  require(
    onset_speed > 0.0 && stop_speed >= 0.0 && stop_speed < onset_speed,
    "need 0 <= stop_speed < onset_speed");
  require(stop_hold >= 0.0, "stop_hold must be >= 0");
  require(
    min_duration > 0.0 && max_duration > min_duration, "need 0 < min_duration < max_duration");
  require(sample_period > 0.0 && fit_period > 0.0, "sample_period and fit_period must be > 0");
  require(
    min_progress >= 0.0 && full_progress > min_progress && full_progress <= 1.0,
    "need 0 <= min_progress < full_progress <= 1");
  require(max_residual > 0.0, "max_residual must be > 0");
  require(max_distance > 0.0, "max_distance must be > 0");
}

ReachPredictor::ReachPredictor(const ReachSettings & settings) : s_(settings) { s_.validate(); }

void ReachPredictor::reset()
{
  active_ = false;
  started_ = false;
  have_previous_ = false;
  peak_speed_ = slow_time_ = 0.0;
  buffer_.clear();
  last_ = ReachPrediction();
}

ReachPrediction ReachPredictor::update(double t, const Eigen::Vector3d & position)
{
  const double dt = started_ ? std::max(0.0, t - last_t_) : 0.0;
  if (started_ && !(t > last_t_))
  {
    return last_;
  }
  started_ = true;
  last_t_ = t;
  if (buffer_.empty() || t - last_sample_t_ >= s_.sample_period - 1e-9)
  {
    buffer_.emplace_back(t, position);
    last_sample_t_ = t;
  }
  while (!buffer_.empty() && buffer_.front().first < t - (s_.max_duration + 1.0))
  {
    buffer_.pop_front();
  }
  // Speed from positions over the window: the newest sample at least speed_window old.
  const std::pair<double, Eigen::Vector3d> * old = nullptr;
  for (auto it = buffer_.rbegin(); it != buffer_.rend(); ++it)
  {
    if (it->first <= t - s_.speed_window + 1e-9)
    {
      old = &*it;
      break;
    }
  }
  if (old == nullptr)
  {
    return last_;
  }
  const double speed = (position - old->second).norm() / (t - old->first);
  if (!active_)
  {
    if (speed > s_.onset_speed)
    {
      active_ = true;
      onset_t_ = old->first;  // the window's start: close to the movement's start
      onset_p_ = old->second;
      peak_speed_ = speed;
      slow_time_ = 0.0;
      last_fit_t_ = t;
      have_previous_ = false;
      last_ = ReachPrediction();
    }
    return last_;
  }
  slow_time_ = speed < s_.stop_speed ? slow_time_ + dt : 0.0;
  if (slow_time_ >= s_.stop_hold)
  {
    active_ = false;  // the reach is over; the next starts at the next onset
    last_ = ReachPrediction();
    return last_;
  }
  peak_speed_ = std::max(peak_speed_, speed);
  if (t - onset_t_ > s_.max_duration + 0.5)
  {
    last_ = ReachPrediction();  // far longer than a reach: not one
    return last_;
  }
  if (speed < 0.995 * peak_speed_ && t - last_fit_t_ >= s_.fit_period - 1e-9)
  {
    last_fit_t_ = t;
    fit(t, position, speed);
  }
  return last_;
}

void ReachPredictor::fit(double t, const Eigen::Vector3d & position, double speed)
{
  ReachPrediction out;
  const Eigen::Vector3d chord = position - onset_p_;
  std::vector<double> ts, s;
  for (const auto & [ti, pi] : buffer_)
  {
    if (ti >= onset_t_ - 1e-9)
    {
      ts.push_back(ti);
      s.push_back(0.0);
    }
  }
  if (chord.norm() < 0.01 || ts.size() < 8)
  {
    last_ = out;
    return;
  }
  const Eigen::Vector3d u = chord.normalized();
  {
    std::size_t k = 0;
    for (const auto & [ti, pi] : buffer_)
    {
      if (ti >= onset_t_ - 1e-9)
      {
        s[k++] = (pi - onset_p_).dot(u);
      }
    }
  }
  const std::size_t n = ts.size();
  // Sum of squared residuals for (T, t0), with D in closed form; infinity if not admissible.
  const auto cost = [&](double T, double t0, double & D_out)
  {
    if (T < s_.min_duration || T > s_.max_duration || (t - t0) / T > 1.05)
    {
      return std::numeric_limits<double>::infinity();
    }
    const double mc = minimum_jerk((onset_t_ - t0) / T);
    double sg = 0.0, gg = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
      const double g = minimum_jerk((ts[i] - t0) / T) - mc;
      sg += s[i] * g;
      gg += g * g;
    }
    if (gg < 1e-12 || !(sg > 0.0))
    {
      return std::numeric_limits<double>::infinity();
    }
    const double D = sg / gg;
    double err = 0.0;
    for (std::size_t i = 0; i < n; ++i)
    {
      const double r = s[i] - D * (minimum_jerk((ts[i] - t0) / T) - mc);
      err += r * r;
    }
    D_out = D;
    return err;
  };
  double best = std::numeric_limits<double>::infinity(), bT = 0.0, bt0 = 0.0, bD = 0.0;
  const auto search =
    [&](double T_lo, double T_hi, double T_step, double off_lo, double off_hi, int n_off)
  {
    for (double T = T_lo; T <= T_hi + 1e-12; T += T_step)
    {
      for (int b = 0; b <= n_off; ++b)
      {
        // Movement start relative to the onset: off_lo .. off_hi (fractions of T).
        const double t0 = onset_t_ + T * (off_lo + (off_hi - off_lo) * b / n_off);
        double D = 0.0;
        const double c = cost(T, t0, D);
        if (c < best)
        {
          best = c;
          bT = T;
          bt0 = t0;
          bD = D;
        }
      }
    }
  };
  // Coarse grid: the movement began up to 0.35 T before the window start (or just after it).
  // Duration and start trade off along a narrow valley, so two refinements follow, each wide
  // enough to slide along it.
  search(s_.min_duration, s_.max_duration, 0.02, -0.35, 0.05, 40);
  if (std::isfinite(best))
  {
    double off = (bt0 - onset_t_) / bT;
    search(bT - 0.06, bT + 0.06, 0.004, off - 0.06, off + 0.06, 40);
    off = (bt0 - onset_t_) / bT;
    search(bT - 0.006, bT + 0.006, 0.0005, off - 0.006, off + 0.006, 24);
  }
  if (!std::isfinite(best))
  {
    last_ = out;
    return;
  }
  const double mc = minimum_jerk((onset_t_ - bt0) / bT);
  const double length = bD * (1.0 - mc);  // from the onset point to the end
  out.duration = bT;
  out.progress = std::clamp((t - bt0) / bT, 0.0, 1.0);
  out.residual = std::sqrt(best / static_cast<double>(n)) / std::max(length, 1e-3);
  out.endpoint = onset_p_ + u * length;
  // Consistency checks against wrong fits of noisy data: the fitted movement must reproduce the
  // speed measured now (same window), and two fits in a row must agree on the end.
  const double tau_now = (t - bt0) / bT;
  const double model_speed =
    bD * (minimum_jerk(tau_now) - minimum_jerk(tau_now - s_.speed_window / bT)) / s_.speed_window;
  const bool speed_ok = std::abs(model_speed - speed) <= std::max(0.03, 0.3 * speed);
  const bool stable = have_previous_ && (out.endpoint - previous_endpoint_).norm() <= 0.02;
  previous_endpoint_ = out.endpoint;
  have_previous_ = true;
  out.valid = out.residual <= s_.max_residual && length <= s_.max_distance &&
              length >= chord.norm() - 0.005 && out.progress >= s_.min_progress && speed_ok &&
              stable;
  out.confidence =
    out.valid ? std::clamp(
                  (out.progress - s_.min_progress) / (s_.full_progress - s_.min_progress), 0.0, 1.0)
              : 0.0;
  last_ = out;
}

}  // namespace fer_handover
