#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

#include <sensor_msgs/msg/imu.hpp>

#include "kalman_filter.hpp"

namespace dart_guidance_cpp
{
namespace guidance_detail
{

inline constexpr double kGravity = 9.80665;
inline constexpr double kEpsilon = 1e-9;

inline double clamp(double value, double lower, double upper)
{
  return std::max(lower, std::min(upper, value));
}

inline std::array<double, 3> normalize(const std::array<double, 3> & vector)
{
  const double norm = std::sqrt(
    vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]);
  if (norm < kEpsilon) {
    return {0.0, 0.0, 0.0};
  }
  return {vector[0] / norm, vector[1] / norm, vector[2] / norm};
}

inline std::array<double, 3> cross(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right)
{
  return {
    left[1] * right[2] - left[2] * right[1],
    left[2] * right[0] - left[0] * right[2],
    left[0] * right[1] - left[1] * right[0],
  };
}

inline std::array<double, 3> add(
  const std::array<double, 3> & left,
  const std::array<double, 3> & right)
{
  return {left[0] + right[0], left[1] + right[1], left[2] + right[2]};
}

inline std::array<double, 3> matVecMul(
  const std::array<std::array<double, 3>, 3> & matrix,
  const std::array<double, 3> & vector)
{
  return {
    matrix[0][0] * vector[0] + matrix[0][1] * vector[1] + matrix[0][2] * vector[2],
    matrix[1][0] * vector[0] + matrix[1][1] * vector[1] + matrix[1][2] * vector[2],
    matrix[2][0] * vector[0] + matrix[2][1] * vector[1] + matrix[2][2] * vector[2],
  };
}

}  // namespace guidance_detail

inline double quaternionToRoll(const sensor_msgs::msg::Imu & msg)
{
  const auto & q = msg.orientation;
  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  return std::atan2(sinr_cosp, cosr_cosp);
}

inline bool quaternionLooksValid(const sensor_msgs::msg::Imu & msg)
{
  const auto & q = msg.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return norm > 0.25;
}

struct GuidanceResult
{
  double yaw_los_angle_rad{0.0};
  double pitch_los_angle_rad{0.0};
  double yaw_los_rate_rad_s{0.0};
  double pitch_los_rate_rad_s{0.0};
  double yaw_overload_g{0.0};
  double pitch_overload_g{0.0};
};

class ProportionalGuidance
{
public:
  void configure(
    double camera_matrix[3][3],
    double navigation_ratio,
    double closing_velocity,
    double position_to_rate_gain,
    double yaw_angle_control_gain,
    double pitch_angle_control_gain,
    double max_overload_g,
    bool roll_compensation,
    double roll_sign,
    bool use_kalman_filter,
    double rate_filter_alpha,
    double kalman_angle_variance,
    double kalman_rate_variance,
    double kalman_process_angle_variance,
    double kalman_process_rate_variance,
    double kalman_measurement_angle_variance,
    double kalman_measurement_rate_variance)
  {
    fx_ = camera_matrix[0][0];
    fy_ = camera_matrix[1][1];
    cx_ = camera_matrix[0][2];
    cy_ = camera_matrix[1][2];
    navigation_ratio_ = navigation_ratio;
    closing_velocity_ = closing_velocity;
    position_to_rate_gain_ = position_to_rate_gain;
    yaw_angle_control_gain_ = yaw_angle_control_gain;
    pitch_angle_control_gain_ = pitch_angle_control_gain;
    max_overload_g_ = max_overload_g;
    roll_compensation_ = roll_compensation;
    roll_sign_ = roll_sign;
    use_kalman_filter_ = use_kalman_filter;
    rate_filter_alpha_ = rate_filter_alpha;
    kalman_angle_variance_ = kalman_angle_variance;
    kalman_rate_variance_ = kalman_rate_variance;
    kalman_process_angle_variance_ = kalman_process_angle_variance;
    kalman_process_rate_variance_ = kalman_process_rate_variance;
    kalman_measurement_angle_variance_ = kalman_measurement_angle_variance;
    kalman_measurement_rate_variance_ = kalman_measurement_rate_variance;

    yaw_filter_.configure(
      kalman_angle_variance,
      kalman_rate_variance,
      kalman_process_angle_variance,
      kalman_process_rate_variance,
      kalman_measurement_angle_variance,
      kalman_measurement_rate_variance);
    pitch_filter_.configure(
      kalman_angle_variance,
      kalman_rate_variance,
      kalman_process_angle_variance,
      kalman_process_rate_variance,
      kalman_measurement_angle_variance,
      kalman_measurement_rate_variance);
    updateCameraModel(image_width, image_height);
  }

  void reset()
  {
    last_los_b_.reset();
    filtered_yaw_dot_ = 0.0;
    filtered_pitch_dot_ = 0.0;
    has_filtered_rate_ = false;
    yaw_filter_ = kalman_utils::AxisKalmanFilter();
    pitch_filter_ = kalman_utils::AxisKalmanFilter();
    yaw_filter_.configure(
      kalman_angle_variance_,
      kalman_rate_variance_,
      kalman_process_angle_variance_,
      kalman_process_rate_variance_,
      kalman_measurement_angle_variance_,
      kalman_measurement_rate_variance_);
    pitch_filter_.configure(
      kalman_angle_variance_,
      kalman_rate_variance_,
      kalman_process_angle_variance_,
      kalman_process_rate_variance_,
      kalman_measurement_angle_variance_,
      kalman_measurement_rate_variance_);
  }

  GuidanceResult lostResult() const
  {
    return GuidanceResult{};
  }

  GuidanceResult update(
    double target_x,
    double target_y,
    double dt,
    double roll_rad,
    const std::array<double, 3> & gyro_b)
  {
    if (target_x < 0.0 || target_y < 0.0) {
      reset();
      return lostResult();
    }

    if (!roll_compensation_) {
      roll_rad = 0.0;
    }
    roll_rad *= roll_sign_;

    const auto los_c = pixelToCameraLos(target_x, target_y);
    const auto los_b = guidance_detail::normalize(guidance_detail::matVecMul(r_bc_, los_c));

    const double cos_roll = std::cos(roll_rad);
    const double sin_roll = std::sin(roll_rad);
    const std::array<std::array<double, 3>, 3> roll_comp = {{
      {{1.0, 0.0, 0.0}},
      {{0.0, cos_roll, sin_roll}},
      {{0.0, -sin_roll, cos_roll}},
    }};
    const auto los_s = guidance_detail::normalize(guidance_detail::matVecMul(roll_comp, los_b));

    auto angles = losAngles(los_s);
    auto los_dot_b = losDotBody(los_b, dt);
    auto los_dot_true_b = guidance_detail::add(
      los_dot_b, guidance_detail::cross(gyro_b, los_b));
    auto los_dot_s = guidance_detail::matVecMul(roll_comp, los_dot_true_b);
    auto rates = losAngleRates(los_s, los_dot_s);

    auto yaw_angle = angles[0];
    auto pitch_angle = angles[1];
    auto yaw_dot = rates[0];
    auto pitch_dot = rates[1];

    if (use_kalman_filter_) {
      auto yaw_state = yaw_filter_.step(yaw_angle, yaw_dot, dt);
      auto pitch_state = pitch_filter_.step(pitch_angle, pitch_dot, dt);
      yaw_angle = yaw_state[0];
      yaw_dot = yaw_state[1];
      pitch_angle = pitch_state[0];
      pitch_dot = pitch_state[1];
    } else {
      auto filtered_rates = filterLosRates(yaw_dot, pitch_dot);
      yaw_dot = filtered_rates[0];
      pitch_dot = filtered_rates[1];
    }

    const double yaw_angle_gain = position_to_rate_gain_ + yaw_angle_control_gain_;
    const double pitch_angle_gain = position_to_rate_gain_ + pitch_angle_control_gain_;
    const double yaw_command_rate = yaw_dot + yaw_angle_gain * yaw_angle;
    const double pitch_command_rate = pitch_dot + pitch_angle_gain * pitch_angle;
    const double yaw_overload_g =
      navigation_ratio_ * closing_velocity_ * yaw_command_rate / guidance_detail::kGravity;
    const double pitch_overload_g =
      navigation_ratio_ * closing_velocity_ * pitch_command_rate / guidance_detail::kGravity;

    GuidanceResult result;
    result.yaw_los_angle_rad = yaw_angle;
    result.pitch_los_angle_rad = pitch_angle;
    result.yaw_los_rate_rad_s = yaw_dot;
    result.pitch_los_rate_rad_s = pitch_dot;
    result.yaw_overload_g = limitOverload(yaw_overload_g);
    result.pitch_overload_g = limitOverload(pitch_overload_g);
    return result;
  }

private:
  std::array<double, 3> pixelToCameraLos(double target_x, double target_y) const
  {
    const double x_n = (target_x - cx_) / fx_;
    const double y_n = (target_y - cy_) / fy_;
    return guidance_detail::normalize({x_n, y_n, 1.0});
  }

  std::array<double, 3> losDotBody(
    const std::array<double, 3> & los_b,
    double dt)
  {
    if (!last_los_b_.has_value() || dt <= 0.0) {
      last_los_b_ = los_b;
      return {0.0, 0.0, 0.0};
    }
    const auto last = last_los_b_.value();
    last_los_b_ = los_b;
    return {
      (los_b[0] - last[0]) / dt,
      (los_b[1] - last[1]) / dt,
      (los_b[2] - last[2]) / dt,
    };
  }

  std::array<double, 2> losAngles(const std::array<double, 3> & los_s) const
  {
    const double rho = std::sqrt(los_s[0] * los_s[0] + los_s[1] * los_s[1]);
    return {std::atan2(los_s[1], los_s[0]), std::atan2(-los_s[2], rho)};
  }

  std::array<double, 2> losAngleRates(
    const std::array<double, 3> & los_s,
    const std::array<double, 3> & los_dot_s) const
  {
    const double x = los_s[0];
    const double y = los_s[1];
    const double z = los_s[2];
    const double xd = los_dot_s[0];
    const double yd = los_dot_s[1];
    const double zd = los_dot_s[2];
    const double rho2 = x * x + y * y;
    if (rho2 < guidance_detail::kEpsilon) {
      return {0.0, 0.0};
    }
    const double rho = std::sqrt(rho2);
    const double yaw_dot = (x * yd - y * xd) / rho2;
    const double pitch_dot = -rho * zd + z * (x * xd + y * yd) / rho;
    return {yaw_dot, pitch_dot};
  }

  std::array<double, 2> filterLosRates(double yaw_dot, double pitch_dot)
  {
    if (rate_filter_alpha_ < 0.0) {
      return {yaw_dot, pitch_dot};
    }
    if (!has_filtered_rate_) {
      filtered_yaw_dot_ = yaw_dot;
      filtered_pitch_dot_ = pitch_dot;
      has_filtered_rate_ = true;
      return {yaw_dot, pitch_dot};
    }

    const double alpha = guidance_detail::clamp(rate_filter_alpha_, 0.0, 1.0);
    filtered_yaw_dot_ = alpha * yaw_dot + (1.0 - alpha) * filtered_yaw_dot_;
    filtered_pitch_dot_ = alpha * pitch_dot + (1.0 - alpha) * filtered_pitch_dot_;
    return {filtered_yaw_dot_, filtered_pitch_dot_};
  }

  double limitOverload(double overload_g) const
  {
    if (max_overload_g_ <= 0.0) {
      return overload_g;
    }
    return guidance_detail::clamp(overload_g, -max_overload_g_, max_overload_g_);
  }

  double fx_{0.0};
  double fy_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  double navigation_ratio_{3.0};
  double closing_velocity_{15.0};
  double position_to_rate_gain_{0.0};
  double yaw_angle_control_gain_{0.0};
  double pitch_angle_control_gain_{0.0};
  double max_overload_g_{6.0};
  bool roll_compensation_{true};
  double roll_sign_{1.0};
  bool use_kalman_filter_{true};
  double rate_filter_alpha_{-1.0};
  double filtered_yaw_dot_{0.0};
  double filtered_pitch_dot_{0.0};
  bool has_filtered_rate_{false};
  std::optional<std::array<double, 3>> last_los_b_;

  double kalman_angle_variance_{0.05};
  double kalman_rate_variance_{1.0};
  double kalman_process_angle_variance_{0.0001};
  double kalman_process_rate_variance_{0.02};
  double kalman_measurement_angle_variance_{0.0025};
  double kalman_measurement_rate_variance_{10.0};
  kalman_utils::AxisKalmanFilter yaw_filter_;
  kalman_utils::AxisKalmanFilter pitch_filter_;

  const std::array<std::array<double, 3>, 3> r_bc_ = {{
    {{0.0, 0.0, 1.0}},
    {{1.0, 0.0, 0.0}},
    {{0.0, 1.0, 0.0}},
  }};
};

}  // namespace dart_guidance_cpp
