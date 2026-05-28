// Adapted from fzoric8/ros2-pid and yashbhaskar/differential_drive_pid_controller
// Generic PID controller with anti-windup
#pragma once

#include <chrono>

namespace jetracer {

class PIDController {
public:
  PIDController() = default;
  PIDController(double kp, double ki, double kd, double max_output, double min_output = 0.0);

  void setGains(double kp, double ki, double kd);
  void setLimits(double max_output, double min_output);
  void setWindupLimit(double limit) { windup_limit_ = limit; }
  void reset();

  double compute(double setpoint, double measurement, double dt);
  double compute(double error, double dt);

  // Getters for monitoring
  double pTerm() const { return p_term_; }
  double iTerm() const { return i_term_; }
  double dTerm() const { return d_term_; }
  double output() const { return output_; }

private:
  double kp_ = 0.0, ki_ = 0.0, kd_ = 0.0;
  double max_output_ = 1.0, min_output_ = -1.0;
  double windup_limit_ = 0.0;

  double integral_ = 0.0;
  double prev_error_ = 0.0;
  double prev_measurement_ = 0.0;  // for derivative-on-measurement

  double p_term_ = 0.0, i_term_ = 0.0, d_term_ = 0.0;
  double output_ = 0.0;
};

}  // namespace jetracer
