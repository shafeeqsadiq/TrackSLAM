#ifndef TARGET_FOLLOWER_CONTROL__PID_CONTROLLER_HPP_
#define TARGET_FOLLOWER_CONTROL__PID_CONTROLLER_HPP_

#include <algorithm>
#include <cmath>

namespace target_follower_control
{

class PIDController
{
public:
  PIDController(double kp = 0.0, double ki = 0.0, double kd = 0.0,
                double min_out = -1.0, double max_out = 1.0,
                double integral_limit = 1.0, double d_filter_alpha = 0.2)
  : kp_(kp), ki_(ki), kd_(kd),
    min_out_(min_out), max_out_(max_out),
    integral_limit_(integral_limit),
    d_filter_alpha_(d_filter_alpha),
    integral_(0.0), prev_error_(0.0),
    filtered_derivative_(0.0), first_run_(true)
  {}

  void setGains(double kp, double ki, double kd)
  {
    kp_ = kp;
    ki_ = ki;
    kd_ = kd;
  }

  void setLimits(double min_out, double max_out, double integral_limit)
  {
    min_out_ = min_out;
    max_out_ = max_out;
    integral_limit_ = integral_limit;
  }

  void reset()
  {
    integral_ = 0.0;
    prev_error_ = 0.0;
    filtered_derivative_ = 0.0;
    first_run_ = true;
  }

  double calculate(double error, double dt)
  {
    if (dt <= 0.0) {
      return 0.0;
    }

    // Proportional Term
    double p_term = kp_ * error;

    // Integral Term with anti-windup clamping
    integral_ += error * dt;
    integral_ = std::clamp(integral_, -integral_limit_, integral_limit_);
    double i_term = ki_ * integral_;

    // Derivative Term with low-pass filter
    double derivative = 0.0;
    if (!first_run_) {
      double raw_derivative = (error - prev_error_) / dt;
      filtered_derivative_ = d_filter_alpha_ * raw_derivative + (1.0 - d_filter_alpha_) * filtered_derivative_;
      derivative = filtered_derivative_;
    } else {
      first_run_ = false;
      filtered_derivative_ = 0.0;
    }
    prev_error_ = error;
    double d_term = kd_ * derivative;

    // Compute Total Command & Clamp
    double output = p_term + i_term + d_term;
    return std::clamp(output, min_out_, max_out_);
  }

private:
  double kp_;
  double ki_;
  double kd_;
  double min_out_;
  double max_out_;
  double integral_limit_;
  double d_filter_alpha_;

  double integral_;
  double prev_error_;
  double filtered_derivative_;
  bool first_run_;
};

}  // namespace target_follower_control

#endif  // TARGET_FOLLOWER_CONTROL__PID_CONTROLLER_HPP_
