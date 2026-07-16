#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include "detector.hpp"
#include "guidance.hpp"

namespace dart_guidance_cpp {

class DartGuidanceNode : public rclcpp::Node {
public:
  DartGuidanceNode() : Node("dart_guidance") {
    declareParameters();
    loadParameters();

    detector_ = std::make_unique<GreenLightDetector>(
        green_h_low_, green_s_low_, green_v_low_, green_h_high_, green_s_high_,
        green_v_high_, detector_min_area_, detector_min_circularity_,
        detector_max_aspect_ratio_diff_, detector_fallback_min_area_,
        detector_median_kernel_);
    configureGuidance();

    pitch_pub_ =
        create_publisher<std_msgs::msg::Float64>(pitch_overload_topic_, 10);
    yaw_pub_ =
        create_publisher<std_msgs::msg::Float64>(yaw_overload_topic_, 10);
    pitch_los_rate_pub_ =
        create_publisher<std_msgs::msg::Float64>(pitch_los_rate_topic_, 10);
    yaw_los_rate_pub_ =
        create_publisher<std_msgs::msg::Float64>(yaw_los_rate_topic_, 10);
    target_pub_ = create_publisher<geometry_msgs::msg::PointStamped>(
        "~/target_pixel", 10);
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 10);
    vis_pub_ = create_publisher<sensor_msgs::msg::Image>(
        get_parameter("visualization_topic").as_string(), 5);

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr msg) { onImage(msg); });
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        get_parameter("camera_info_topic").as_string(), rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
          onCameraInfo(msg);
        });
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { onImu(msg); });
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        gyro_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { onGyro(msg); });

    publishZeroOverload();
    RCLCPP_INFO(get_logger(),
                "Dart C++ guidance ready. image=[%s], outputs=[%s, %s], "
                "yaw_output_sign=%.1f, pitch_gravity_comp=%.2f g.",
                image_topic_.c_str(), pitch_overload_topic_.c_str(),
                yaw_overload_topic_.c_str(), yaw_output_sign_,
                pitch_gravity_compensation_enabled_
                    ? pitch_gravity_compensation_g_
                    : 0.0);
  }

private:
  void declareParameters() {
    declare_parameter("enable", true);
    declare_parameter("image_topic", "/dart_projectile/nose_camera/image_raw");
    declare_parameter("camera_info_topic",
                      "/dart_projectile/nose_camera/camera_info");
    declare_parameter("imu_topic", "/dart_projectile/imu/data");
    declare_parameter("gyro_topic", "/dart_projectile/gyro/data");
    declare_parameter("pitch_overload_topic",
                      "/dart_launcher/pitch_overload_g");
    declare_parameter("yaw_overload_topic", "/dart_launcher/yaw_overload_g");
    declare_parameter("pitch_los_rate_topic",
                      "/dart_launcher/pitch_los_rate_rad_s");
    declare_parameter("yaw_los_rate_topic",
                      "/dart_launcher/yaw_los_rate_rad_s");
    declare_parameter("publish_zero_on_lost", true);
    declare_parameter("use_image_size_from_msg", true);
    declare_parameter("max_dt_sec", 0.2);
    declare_parameter("status_period_sec", 0.5);
    declare_parameter("visualization_topic", "~/detection_vis");

    declare_parameter("navigation_ratio", 3.0);
    declare_parameter("yaw_navigation_ratio",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("pitch_navigation_ratio",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("closing_velocity", 15.0);
    declare_parameter("yaw_closing_velocity",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("pitch_closing_velocity",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("yaw_angle_control_gain", 0.0);
    declare_parameter("pitch_angle_control_gain", 0.0);
    declare_parameter("rate_filter_alpha", -1.0);
    declare_parameter("use_kalman_filter", true);
    declare_parameter("kalman_angle_variance", 0.05);
    declare_parameter("kalman_rate_variance", 1.0);
    declare_parameter("kalman_process_angle_variance", 0.0001);
    declare_parameter("kalman_process_rate_variance", 0.02);
    declare_parameter("kalman_measurement_angle_variance", 0.0025);
    declare_parameter("kalman_measurement_rate_variance", 10.0);
    declareAxisKalmanParameters("yaw");
    declareAxisKalmanParameters("pitch");
    declare_parameter("max_overload_g", 6.0);
    declare_parameter("yaw_max_overload_g",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("pitch_max_overload_g",
                      std::numeric_limits<double>::quiet_NaN());
    declare_parameter("roll_compensation", true);
    declare_parameter("roll_sign", 1.0);
    declare_parameter("convert_ros_gyro_to_guidance_body", true);
    declare_parameter("yaw_output_sign", -1.0);
    declare_parameter("pitch_output_sign", 1.0);
    declare_parameter("pitch_gravity_compensation_enabled", true);
    declare_parameter("pitch_gravity_compensation_g", 1.0);
    declare_parameter("pitch_gravity_compensation_sign", 1.0);
    declare_parameter("pitch_gravity_compensation_use_imu_pitch", true);

    declare_parameter("green_h_low", 45);
    declare_parameter("green_s_low", 80);
    declare_parameter("green_v_low", 120);
    declare_parameter("green_h_high", 85);
    declare_parameter("green_s_high", 255);
    declare_parameter("green_v_high", 255);
    declare_parameter("detector_min_area", 3.0);
    declare_parameter("detector_min_circularity", 0.2);
    declare_parameter("detector_max_aspect_ratio_diff", 0.8);
    declare_parameter("detector_fallback_min_area", 1.0);
    declare_parameter("detector_median_kernel", 1);
  }

  void loadParameters() {
    enable_ = get_parameter("enable").as_bool();
    image_topic_ = get_parameter("image_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    gyro_topic_ = get_parameter("gyro_topic").as_string();
    pitch_overload_topic_ = get_parameter("pitch_overload_topic").as_string();
    yaw_overload_topic_ = get_parameter("yaw_overload_topic").as_string();
    pitch_los_rate_topic_ = get_parameter("pitch_los_rate_topic").as_string();
    yaw_los_rate_topic_ = get_parameter("yaw_los_rate_topic").as_string();
    publish_zero_on_lost_ = get_parameter("publish_zero_on_lost").as_bool();
    use_image_size_from_msg_ =
        get_parameter("use_image_size_from_msg").as_bool();
    max_dt_sec_ = get_parameter("max_dt_sec").as_double();
    status_period_sec_ = get_parameter("status_period_sec").as_double();

    const double navigation_ratio =
        get_parameter("navigation_ratio").as_double();
    yaw_navigation_ratio_ =
        axisParameterOrDefault("yaw_navigation_ratio", navigation_ratio);
    pitch_navigation_ratio_ =
        axisParameterOrDefault("pitch_navigation_ratio", navigation_ratio);
    const double closing_velocity =
        get_parameter("closing_velocity").as_double();
    yaw_closing_velocity_ =
        axisParameterOrDefault("yaw_closing_velocity", closing_velocity);
    pitch_closing_velocity_ =
        axisParameterOrDefault("pitch_closing_velocity", closing_velocity);
    yaw_angle_control_gain_ =
        get_parameter("yaw_angle_control_gain").as_double();
    pitch_angle_control_gain_ =
        get_parameter("pitch_angle_control_gain").as_double();
    rate_filter_alpha_ = get_parameter("rate_filter_alpha").as_double();
    use_kalman_filter_ = get_parameter("use_kalman_filter").as_bool();
    kalman_parameters_.angle_variance =
        get_parameter("kalman_angle_variance").as_double();
    kalman_parameters_.rate_variance =
        get_parameter("kalman_rate_variance").as_double();
    kalman_parameters_.process_angle_variance =
        get_parameter("kalman_process_angle_variance").as_double();
    kalman_parameters_.process_rate_variance =
        get_parameter("kalman_process_rate_variance").as_double();
    kalman_parameters_.measurement_angle_variance =
        get_parameter("kalman_measurement_angle_variance").as_double();
    kalman_parameters_.measurement_rate_variance =
        get_parameter("kalman_measurement_rate_variance").as_double();
    yaw_kalman_parameters_ =
        loadAxisKalmanParameters("yaw", kalman_parameters_);
    pitch_kalman_parameters_ =
        loadAxisKalmanParameters("pitch", kalman_parameters_);
    const double max_overload_g = get_parameter("max_overload_g").as_double();
    yaw_max_overload_g_ =
        axisParameterOrDefault("yaw_max_overload_g", max_overload_g);
    pitch_max_overload_g_ =
        axisParameterOrDefault("pitch_max_overload_g", max_overload_g);
    roll_compensation_ = get_parameter("roll_compensation").as_bool();
    roll_sign_ = get_parameter("roll_sign").as_double();
    convert_ros_gyro_to_guidance_body_ =
        get_parameter("convert_ros_gyro_to_guidance_body").as_bool();
    yaw_output_sign_ = get_parameter("yaw_output_sign").as_double();
    pitch_output_sign_ = get_parameter("pitch_output_sign").as_double();
    pitch_gravity_compensation_enabled_ =
        get_parameter("pitch_gravity_compensation_enabled").as_bool();
    pitch_gravity_compensation_g_ =
        get_parameter("pitch_gravity_compensation_g").as_double();
    pitch_gravity_compensation_sign_ =
        get_parameter("pitch_gravity_compensation_sign").as_double();
    pitch_gravity_compensation_use_imu_pitch_ =
        get_parameter("pitch_gravity_compensation_use_imu_pitch").as_bool();

    green_h_low_ = static_cast<int>(get_parameter("green_h_low").as_int());
    green_s_low_ = static_cast<int>(get_parameter("green_s_low").as_int());
    green_v_low_ = static_cast<int>(get_parameter("green_v_low").as_int());
    green_h_high_ = static_cast<int>(get_parameter("green_h_high").as_int());
    green_s_high_ = static_cast<int>(get_parameter("green_s_high").as_int());
    green_v_high_ = static_cast<int>(get_parameter("green_v_high").as_int());
    detector_min_area_ = get_parameter("detector_min_area").as_double();
    detector_min_circularity_ =
        get_parameter("detector_min_circularity").as_double();
    detector_max_aspect_ratio_diff_ =
        get_parameter("detector_max_aspect_ratio_diff").as_double();
    detector_fallback_min_area_ =
        get_parameter("detector_fallback_min_area").as_double();
    detector_median_kernel_ =
        static_cast<int>(get_parameter("detector_median_kernel").as_int());
  }

  double axisParameterOrDefault(const std::string &name,
                                double default_value) const {
    const double value = get_parameter(name).as_double();
    return std::isfinite(value) ? value : default_value;
  }

  void declareAxisKalmanParameters(const std::string &axis) {
    const double use_common_default = std::numeric_limits<double>::quiet_NaN();
    declare_parameter(axis + "_kalman_angle_variance", use_common_default);
    declare_parameter(axis + "_kalman_rate_variance", use_common_default);
    declare_parameter(axis + "_kalman_process_angle_variance",
                      use_common_default);
    declare_parameter(axis + "_kalman_process_rate_variance",
                      use_common_default);
    declare_parameter(axis + "_kalman_measurement_angle_variance",
                      use_common_default);
    declare_parameter(axis + "_kalman_measurement_rate_variance",
                      use_common_default);
  }

  KalmanFilterParameters
  loadAxisKalmanParameters(const std::string &axis,
                           const KalmanFilterParameters &defaults) const {
    KalmanFilterParameters parameters = defaults;
    parameters.angle_variance = axisParameterOrDefault(
        axis + "_kalman_angle_variance", defaults.angle_variance);
    parameters.rate_variance = axisParameterOrDefault(
        axis + "_kalman_rate_variance", defaults.rate_variance);
    parameters.process_angle_variance =
        axisParameterOrDefault(axis + "_kalman_process_angle_variance",
                               defaults.process_angle_variance);
    parameters.process_rate_variance = axisParameterOrDefault(
        axis + "_kalman_process_rate_variance", defaults.process_rate_variance);
    parameters.measurement_angle_variance =
        axisParameterOrDefault(axis + "_kalman_measurement_angle_variance",
                               defaults.measurement_angle_variance);
    parameters.measurement_rate_variance =
        axisParameterOrDefault(axis + "_kalman_measurement_rate_variance",
                               defaults.measurement_rate_variance);
    return parameters;
  }

  void configureGuidance() {
    // K230 GC2093 standard lens fallback. CameraInfo overrides this at runtime.
    const double default_width = 320.0;
    const double default_height = 183.0;
    const double deg_to_rad = 3.14159265358979323846 / 180.0;
    const double default_horizontal_fov_rad = 65.0 * deg_to_rad;
    const double default_vertical_fov_rad = 40.0 * deg_to_rad;
    const double default_fx =
        default_width / (2.0 * std::tan(default_horizontal_fov_rad / 2.0));
    const double default_fy =
        default_height / (2.0 * std::tan(default_vertical_fov_rad / 2.0));
    const double default_cx = default_width / 2.0;
    const double default_cy = default_height / 2.0;
    double K[3][3] = {
        {default_fx, 0.0, default_cx},
        {0.0, default_fy, default_cy},
        {0.0, 0.0, 1.0},
    };
    guidance_.configure(
        K, yaw_navigation_ratio_, pitch_navigation_ratio_,
        yaw_closing_velocity_, pitch_closing_velocity_, yaw_angle_control_gain_,
        pitch_angle_control_gain_, yaw_max_overload_g_, pitch_max_overload_g_,
        roll_compensation_, roll_sign_, use_kalman_filter_, rate_filter_alpha_,
        yaw_kalman_parameters_, pitch_kalman_parameters_);
  }

  void onImu(sensor_msgs::msg::Imu::ConstSharedPtr msg) {
    if (!quaternionLooksValid(*msg)) {
      return;
    }
    latest_roll_rad_ = quaternionToRoll(*msg);
    latest_pitch_rad_ = quaternionToPitch(*msg);
    has_roll_ = true;
    has_pitch_ = true;
  }

  void onGyro(sensor_msgs::msg::Imu::ConstSharedPtr msg) {
    if (convert_ros_gyro_to_guidance_body_) {
      latest_gyro_b_ = {
          msg->angular_velocity.x,
          -msg->angular_velocity.y,
          -msg->angular_velocity.z,
      };
    } else {
      latest_gyro_b_ = {
          msg->angular_velocity.x,
          msg->angular_velocity.y,
          msg->angular_velocity.z,
      };
    }
  }

  void onCameraInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
    camera_fx_ = msg->k[0];
    camera_fy_ = msg->k[4];
    camera_cx_ = msg->k[2];
    camera_cy_ = msg->k[5];
    has_camera_info_ = true;
  }

  void onImage(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    if (!enable_) {
      publishZeroOverload();
      return;
    }

    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8);
    } catch (const cv_bridge::Exception &exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "Failed to convert camera image to RGB8: %s",
                           exc.what());
      return;
    }

    if (use_image_size_from_msg_ && has_camera_info_) {
      guidance_.setCameraMatrix(camera_fx_, camera_fy_, camera_cx_, camera_cy_);
    }

    const double dt = imageDt(msg);
    const auto detection = detector_->detect(cv_ptr->image);
    if (!detection.detected) {
      guidance_.predictKalman(dt);
      if (publish_zero_on_lost_) {
        publishZeroOverload();
      }
      publishTargetPixel(msg, -1.0, -1.0, false);
      publishStatus(detection, guidance_.lostResult(), false);
      publishLosRate(0.0, 0.0);
      publishVisualization(*msg, cv_ptr, detection);
      return;
    }

    const double roll_rad = has_roll_ ? latest_roll_rad_ : 0.0;
    const auto result = guidance_.update(detection.x, detection.y, dt, roll_rad,
                                         latest_gyro_b_);

    const double pitch_gravity_comp_g = pitchGravityCompensationG();
    const double pitch_cmd_g =
        pitch_output_sign_ * result.pitch_overload_g + pitch_gravity_comp_g;
    const double yaw_cmd_g = yaw_output_sign_ * result.yaw_overload_g;
    publishOverload(pitch_cmd_g, yaw_cmd_g);
    publishLosRate(result.pitch_los_rate_rad_s, result.yaw_los_rate_rad_s);
    publishTargetPixel(msg, detection.x, detection.y, true);
    publishStatus(detection, result, true, pitch_cmd_g, yaw_cmd_g,
                  pitch_gravity_comp_g);
    publishVisualization(*msg, cv_ptr, detection);
  }

  double pitchGravityCompensationG() const {
    if (!pitch_gravity_compensation_enabled_) {
      return 0.0;
    }

    double pitch_rad = 0.0;
    if (pitch_gravity_compensation_use_imu_pitch_ && has_pitch_) {
      pitch_rad = latest_pitch_rad_;
    }

    const double pitch_axis_projection = std::max(0.0, std::cos(pitch_rad));
    return pitch_gravity_compensation_sign_ * pitch_gravity_compensation_g_ *
           pitch_axis_projection;
  }

  double imageDt(sensor_msgs::msg::Image::ConstSharedPtr msg) {
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() == 0) {
      stamp = now();
    }

    if (!has_last_image_time_) {
      last_image_time_ = stamp;
      has_last_image_time_ = true;
      return 0.0;
    }

    double dt = (stamp - last_image_time_).seconds();
    last_image_time_ = stamp;
    if (dt <= 0.0 || dt > max_dt_sec_) {
      guidance_.reset();
      return 0.0;
    }
    return dt;
  }

  void publishOverload(double pitch_g, double yaw_g) {
    std_msgs::msg::Float64 pitch_msg;
    std_msgs::msg::Float64 yaw_msg;
    pitch_msg.data = pitch_g;
    yaw_msg.data = yaw_g;
    pitch_pub_->publish(pitch_msg);
    yaw_pub_->publish(yaw_msg);
  }

  void publishZeroOverload() { publishOverload(0.0, 0.0); }

  void publishLosRate(double pitch_rate_rad_s, double yaw_rate_rad_s) {
    std_msgs::msg::Float64 pitch_msg;
    std_msgs::msg::Float64 yaw_msg;
    pitch_msg.data = pitch_rate_rad_s;
    yaw_msg.data = yaw_rate_rad_s;
    pitch_los_rate_pub_->publish(pitch_msg);
    yaw_los_rate_pub_->publish(yaw_msg);
  }

  void publishTargetPixel(sensor_msgs::msg::Image::ConstSharedPtr image_msg,
                          double x, double y, bool detected) {
    geometry_msgs::msg::PointStamped msg;
    msg.header = image_msg->header;
    msg.point.x = x;
    msg.point.y = y;
    msg.point.z = detected ? 1.0 : 0.0;
    target_pub_->publish(msg);
  }

  void publishStatus(const DetectionResult &detection,
                     const GuidanceResult &result, bool detected,
                     double pitch_cmd_g = 0.0, double yaw_cmd_g = 0.0,
                     double pitch_gravity_comp_g = 0.0) {
    const auto stamp = now();
    if (has_last_status_time_ &&
        (stamp - last_status_time_).seconds() < status_period_sec_) {
      return;
    }
    last_status_time_ = stamp;
    has_last_status_time_ = true;

    std::ostringstream stream;
    if (!detected) {
      stream << "target lost, overload=(0.00, 0.00) g";
    } else {
      stream << "target=(" << detection.x << ", " << detection.y
             << "), area=" << detection.area << ", los=("
             << result.yaw_los_angle_rad << ", " << result.pitch_los_angle_rad
             << ") rad, overload=(pitch " << pitch_cmd_g << ", yaw "
             << yaw_cmd_g << ") g, pitch_gravity_comp=" << pitch_gravity_comp_g
             << " g";
    }

    std_msgs::msg::String msg;
    msg.data = stream.str();
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s", msg.data.c_str());
  }

  void publishVisualization(const sensor_msgs::msg::Image &raw_msg,
                            cv_bridge::CvImagePtr &cv_ptr,
                            const DetectionResult &detection) {
    if (vis_pub_->get_subscription_count() == 0) {
      return;
    }

    auto &image = cv_ptr->image;
    const int aim_x = image.cols / 2;
    const int aim_y = image.rows / 2;

    // --- RGB8 encoding: cv::Scalar order is (R, G, B) ---

    // Aim point (image center): blue dot + cross
    cv::circle(image, cv::Point(aim_x, aim_y), 4, cv::Scalar(0, 0, 255), -1);
    cv::line(image, cv::Point(aim_x - 8, aim_y), cv::Point(aim_x + 8, aim_y),
             cv::Scalar(0, 0, 255), 1);
    cv::line(image, cv::Point(aim_x, aim_y - 8), cv::Point(aim_x, aim_y + 8),
             cv::Scalar(0, 0, 255), 1);

    if (detection.detected) {
      const int tx = static_cast<int>(std::round(detection.x));
      const int ty = static_cast<int>(std::round(detection.y));

      // Target red bounding box
      cv::rectangle(image, detection.bbox, cv::Scalar(255, 0, 0), 2);

      // Target center green cross + dot
      cv::line(image, cv::Point(tx - 8, ty), cv::Point(tx + 8, ty),
               cv::Scalar(0, 255, 0), 2);
      cv::line(image, cv::Point(tx, ty - 8), cv::Point(tx, ty + 8),
               cv::Scalar(0, 255, 0), 2);
      cv::circle(image, cv::Point(tx, ty), 3, cv::Scalar(0, 255, 0), -1);

      // Yellow line: aim point -> target center
      cv::line(image, cv::Point(aim_x, aim_y), cv::Point(tx, ty),
               cv::Scalar(255, 255, 0), 1);
    }

    auto vis_msg = cv_ptr->toImageMsg();
    vis_msg->header = raw_msg.header;
    vis_pub_->publish(*vis_msg);
  }

  bool enable_{true};
  bool publish_zero_on_lost_{true};
  bool use_image_size_from_msg_{true};
  double max_dt_sec_{0.2};
  double status_period_sec_{0.5};
  std::string image_topic_;
  std::string imu_topic_;
  std::string gyro_topic_;
  std::string pitch_overload_topic_;
  std::string yaw_overload_topic_;
  std::string pitch_los_rate_topic_;
  std::string yaw_los_rate_topic_;

  double yaw_navigation_ratio_{3.0};
  double pitch_navigation_ratio_{3.0};
  double yaw_closing_velocity_{15.0};
  double pitch_closing_velocity_{15.0};
  double yaw_angle_control_gain_{0.0};
  double pitch_angle_control_gain_{0.0};
  double rate_filter_alpha_{-1.0};
  bool use_kalman_filter_{true};
  KalmanFilterParameters kalman_parameters_;
  KalmanFilterParameters yaw_kalman_parameters_;
  KalmanFilterParameters pitch_kalman_parameters_;
  double yaw_max_overload_g_{6.0};
  double pitch_max_overload_g_{6.0};
  bool roll_compensation_{true};
  double roll_sign_{1.0};
  bool convert_ros_gyro_to_guidance_body_{true};
  double yaw_output_sign_{-1.0};
  double pitch_output_sign_{1.0};
  bool pitch_gravity_compensation_enabled_{true};
  double pitch_gravity_compensation_g_{1.0};
  double pitch_gravity_compensation_sign_{1.0};
  bool pitch_gravity_compensation_use_imu_pitch_{true};

  int green_h_low_{45};
  int green_s_low_{80};
  int green_v_low_{120};
  int green_h_high_{85};
  int green_s_high_{255};
  int green_v_high_{255};
  double detector_min_area_{3.0};
  double detector_min_circularity_{0.2};
  double detector_max_aspect_ratio_diff_{0.8};
  double detector_fallback_min_area_{1.0};
  int detector_median_kernel_{1};

  ProportionalGuidance guidance_;
  std::unique_ptr<GreenLightDetector> detector_;
  std::array<double, 3> latest_gyro_b_{0.0, 0.0, 0.0};
  double latest_roll_rad_{0.0};
  double latest_pitch_rad_{0.0};
  bool has_roll_{false};
  bool has_pitch_{false};
  bool has_last_image_time_{false};
  rclcpp::Time last_image_time_;
  bool has_last_status_time_{false};
  rclcpp::Time last_status_time_;

  double camera_fx_{0.0};
  double camera_fy_{0.0};
  double camera_cx_{0.0};
  double camera_cy_{0.0};
  bool has_camera_info_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr
      camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_los_rate_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_los_rate_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr vis_pub_;
};

} // namespace dart_guidance_cpp

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<dart_guidance_cpp::DartGuidanceNode>());
  rclcpp::shutdown();
  return 0;
}
