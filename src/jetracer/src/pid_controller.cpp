// PID Controller implementation
#include <jetracer/pid_controller.hpp>
#include <algorithm>
#include <cmath>

namespace jetracer {

PIDController::PIDController(double kp, double ki, double kd,
                             double max_output, double min_output)
    : kp_(kp), ki_(ki), kd_(kd), max_output_(max_output), min_output_(min_output) {}

void PIDController::setGains(double kp, double ki, double kd) {
  kp_ = kp; ki_ = ki; kd_ = kd;
}

void PIDController::setLimits(double max_output, double min_output) {
  max_output_ = max_output;
  min_output_ = min_output;
}

void PIDController::reset() {
  integral_ = 0.0;
  prev_error_ = 0.0;
  prev_measurement_ = 0.0;
  p_term_ = i_term_ = d_term_ = 0.0;
  output_ = 0.0;
}

double PIDController::compute(double setpoint, double measurement, double dt) {
  double error = setpoint - measurement;
  return compute(error, dt);
}

double PIDController::compute(double error, double dt) {
  if (dt <= 0.0) return output_;

  // Proportional
  p_term_ = kp_ * error;

  // Integral with anti-windup
  integral_ += ki_ * error * dt;
  if (windup_limit_ > 0.0)
    integral_ = std::clamp(integral_, -windup_limit_, windup_limit_);
  i_term_ = integral_;

  // Derivative on error (with low-pass via division by dt)
  d_term_ = (error - prev_error_) / dt * kd_;

  // Compute output and clamp
  output_ = p_term_ + i_term_ + d_term_;
  output_ = std::clamp(output_, min_output_, max_output_);

  prev_error_ = error;
  return output_;
}

}  // namespace jetracer
