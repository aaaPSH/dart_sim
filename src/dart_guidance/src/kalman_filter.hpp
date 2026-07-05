#pragma once

/// @file kalman_filter.hpp
/// @brief Generic 2-state Kalman filter for angle/rate tracking.
///
/// This is a self-contained, header-only utility with no dependencies beyond
/// the C++ standard library.  It can be dropped into any project that needs
/// a light-weight constant-velocity Kalman filter for a single axis.
///
/// Typical usage:
/// @code
///   #include "kalman_filter.hpp"
///
///   kalman_utils::AxisKalmanFilter filter;
///   filter.configure(0.05, 1.0, 0.0001, 0.02, 0.0025, 10.0);
///   // ... on each measurement:
///   auto state = filter.step(measured_angle, measured_rate, dt);
///   double filtered_angle = state[0];
///   double filtered_rate  = state[1];
/// @endcode

#include <array>
#include <cmath>

namespace kalman_utils
{

namespace detail
{

/// 2×2 matrix multiplication (row-major flat array).
inline std::array<double, 4> mat2Mul(
  const std::array<double, 4> & left,
  const std::array<double, 4> & right)
{
  return {
    left[0] * right[0] + left[1] * right[2],
    left[0] * right[1] + left[1] * right[3],
    left[2] * right[0] + left[3] * right[2],
    left[2] * right[1] + left[3] * right[3],
  };
}

/// 2×2 matrix transpose.
inline std::array<double, 4> mat2Transpose(const std::array<double, 4> & matrix)
{
  return {matrix[0], matrix[2], matrix[1], matrix[3]};
}

}  // namespace detail

/// @brief 2-state linear Kalman filter for tracking an angle and its rate.
///
/// State vector:      x = [angle, rate]^T
/// Process model:     constant-velocity
///                    angle_{k+1} = angle_k + dt · rate_k + w_angle
///                    rate_{k+1}  = rate_k                  + w_rate
/// Measurement model: direct observation of both states (H = I)
///                    z = [angle_meas, rate_meas]^T + v
///
/// The covariance update uses the Joseph form for numerical stability.
///
/// All six variance parameters are configurable at runtime via configure().
class AxisKalmanFilter
{
public:
  AxisKalmanFilter() = default;

  /// @brief Construct and configure in one call.
  /// @see configure()
  AxisKalmanFilter(
    double angle_variance,
    double rate_variance,
    double process_angle_variance,
    double process_rate_variance,
    double measurement_angle_variance,
    double measurement_rate_variance)
  {
    configure(
      angle_variance,
      rate_variance,
      process_angle_variance,
      process_rate_variance,
      measurement_angle_variance,
      measurement_rate_variance);
  }

  /// @brief Set all noise / initial-uncertainty parameters.
  ///
  /// @param angle_variance
  ///   Initial covariance diagonal for the angle state (P_00).
  ///   Typical range: 0.01 – 0.1 rad².
  /// @param rate_variance
  ///   Initial covariance diagonal for the rate state (P_11).
  ///   Typical range: 0.1 – 10 (rad/s)².
  /// @param process_angle_variance
  ///   Process noise added to the angle prediction each step (Q_00).
  ///   Typical range: 1e-5 – 1e-3 rad².
  /// @param process_rate_variance
  ///   Process noise added to the rate prediction each step (Q_11).
  ///   Typical range: 0.001 – 0.1 (rad/s)².
  /// @param measurement_angle_variance
  ///   Measurement noise variance for angle observations (R_00).
  ///   Typical range: 0.001 – 0.01 rad².
  /// @param measurement_rate_variance
  ///   Measurement noise variance for rate observations (R_11).
  ///   Typical range: 1 – 100 (rad/s)².
  void configure(
    double angle_variance,
    double rate_variance,
    double process_angle_variance,
    double process_rate_variance,
    double measurement_angle_variance,
    double measurement_rate_variance)
  {
    angle_variance_ = angle_variance;
    rate_variance_ = rate_variance;
    process_angle_variance_ = process_angle_variance;
    process_rate_variance_ = process_rate_variance;
    measurement_angle_variance_ = measurement_angle_variance;
    measurement_rate_variance_ = measurement_rate_variance;
  }

  /// @brief (Re-)initialise the filter with a known state.
  ///
  /// Sets the state estimate to (@p angle, @p rate) and resets the
  /// covariance to diag(angle_variance_, rate_variance_).
  ///
  /// @param angle  Initial angle estimate [rad].
  /// @param rate   Initial rate estimate [rad/s].
  void reset(double angle, double rate)
  {
    x_ = {angle, rate};
    p_ = {angle_variance_, 0.0, 0.0, rate_variance_};
    initialized_ = true;
  }

  /// @brief Run one predict + update cycle.
  ///
  /// If the filter has not been initialised yet, the very first call acts
  /// like reset(@p angle, @p rate) and returns that initial state unchanged.
  ///
  /// @param angle  Current measurement of the angle [rad].
  /// @param rate   Current measurement of the angular rate [rad/s].
  /// @param dt     Time step since the previous measurement [s].
  ///               Values ≤ 0 are clamped to 0 (prediction degenerates to
  ///               identity, only the measurement update is applied).
  /// @return       Posterior state estimate {filtered_angle, filtered_rate}.
  std::array<double, 2> step(double angle, double rate, double dt)
  {
    // --- initialisation on first call ---
    if (!initialized_) {
      reset(angle, rate);
      return x_;
    }

    // Clamp negative dt to zero (e.g. first frame or time reset).
    dt = std::max(0.0, dt);

    // ===================================================================
    //  PREDICT
    // ===================================================================
    // State transition:  x = F · x
    //   F = [[1, dt],
    //        [0,  1]]
    x_[0] = x_[0] + dt * x_[1];   // angle += dt · rate

    // Covariance prediction:  P = F · P · F^T + Q
    // Expanded by hand (2×2) to avoid a matrix-library dependency.
    const double p00 = p_[0] + dt * (p_[2] + p_[1]) + dt * dt * p_[3] +
      process_angle_variance_;
    const double p01 = p_[1] + dt * p_[3];
    const double p10 = p_[2] + dt * p_[3];
    const double p11 = p_[3] + process_rate_variance_;
    p_ = {p00, p01, p10, p11};

    // ===================================================================
    //  UPDATE
    // ===================================================================
    // Innovation covariance:  S = P + R   (H = I)
    const double s00 = p_[0] + measurement_angle_variance_;
    const double s01 = p_[1];
    const double s10 = p_[2];
    const double s11 = p_[3] + measurement_rate_variance_;
    const double det = s00 * s11 - s01 * s10;

    // Bail out if S is (near-)singular – numerical safeguard.
    if (std::abs(det) < 1e-12) {
      return x_;
    }

    // Kalman gain:  K = P · S⁻¹
    const std::array<double, 4> inv_s = {
      s11 / det, -s01 / det,
      -s10 / det, s00 / det,
    };
    const std::array<double, 4> k = detail::mat2Mul(p_, inv_s);

    // State update:  x = x + K · (z - x)
    const double y0 = angle - x_[0];
    const double y1 = rate - x_[1];
    x_[0] += k[0] * y0 + k[1] * y1;
    x_[1] += k[2] * y0 + k[3] * y1;

    // Covariance update (Joseph form):
    //   P = (I - K·H)·P·(I - K·H)^T + K·R·K^T
    const std::array<double, 4> identity_minus_k = {
      1.0 - k[0], -k[1],
      -k[2], 1.0 - k[3],
    };
    const auto left = detail::mat2Mul(
      detail::mat2Mul(identity_minus_k, p_),
      detail::mat2Transpose(identity_minus_k));

    // K · R · K^T  (expanded, R is diagonal)
    const std::array<double, 4> krkt = {
      k[0] * k[0] * measurement_angle_variance_ +
        k[1] * k[1] * measurement_rate_variance_,
      k[0] * k[2] * measurement_angle_variance_ +
        k[1] * k[3] * measurement_rate_variance_,
      k[2] * k[0] * measurement_angle_variance_ +
        k[3] * k[1] * measurement_rate_variance_,
      k[2] * k[2] * measurement_angle_variance_ +
        k[3] * k[3] * measurement_rate_variance_,
    };
    p_ = {
      left[0] + krkt[0],
      left[1] + krkt[1],
      left[2] + krkt[2],
      left[3] + krkt[3],
    };

    return x_;
  }

  /// @brief True once reset() or the first step() has been called.
  bool isInitialized() const { return initialized_; }

  /// @brief Read-only access to the current state estimate [angle, rate].
  const std::array<double, 2> & state() const { return x_; }

  /// @brief Read-only access to the current covariance (flat 2×2, row-major).
  const std::array<double, 4> & covariance() const { return p_; }

private:
  bool initialized_{false};

  /// State: [angle, rate]
  std::array<double, 2> x_{0.0, 0.0};

  /// Covariance matrix (2×2 row-major): {P00, P01, P10, P11}
  std::array<double, 4> p_{1.0, 0.0, 0.0, 1.0};

  // ---- configurable parameters (set via configure()) -----------------------
  double angle_variance_{0.05};
  double rate_variance_{1.0};
  double process_angle_variance_{0.0001};
  double process_rate_variance_{0.02};
  double measurement_angle_variance_{0.0025};
  double measurement_rate_variance_{10.0};
};

}  // namespace kalman_utils
