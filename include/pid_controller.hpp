#pragma once

#include <algorithm>

/// Simple PID controller with integral clamping (anti-windup).
///
/// Sign convention: error = current - goal (kept from the original code,
/// the caller relies on this sign).
/// MEMO: the usual textbook form is error = goal - current. With this sign,
///       a positive kp gives an output with the SAME sign as (current - goal).
///
/// MEMO: everything is defined in this header (no .cpp file). Functions
///       defined inside the class body are implicitly inline, so this header
///       can be included from several .cpp files without link errors.
class PIDController
{
public:
  PIDController(
    double kp, double ki, double kd,
    double i_max = 0.2, double i_min = -0.2)
  : kp_(kp), ki_(ki), kd_(kd),
    i_max_(i_max), i_min_(i_min)
  {}

  /// @param current  current value
  /// @param goal     goal value
  /// @param dt       elapsed time since the previous call [s]
  /// @return         control input (0 if dt <= 0)
  double compute(double current, double goal, double dt)
  {
    if (dt <= 0.0) {return 0.0;}

    const double error = current - goal;

    // [API] std::clamp(v, lo, hi)  (<algorithm>, C++17)
    //   returns lo if v < lo, hi if v > hi, otherwise v.
    //   lo must be <= hi (undefined behavior otherwise).
    integral_ = std::clamp(integral_ + error * dt, i_min_, i_max_);

    const double derivative = (error - prev_error_) / dt;
    prev_error_ = error;

    return kp_ * error + ki_ * integral_ + kd_ * derivative;
  }

  void reset()
  {
    integral_ = 0.0;
    prev_error_ = 0.0;
  }

private:
  double kp_, ki_, kd_;
  double i_max_, i_min_;
  double integral_{0.0};
  double prev_error_{0.0};
};
