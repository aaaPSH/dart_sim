#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace dart_guidance_cpp
{

struct DetectionResult
{
  bool detected{false};
  double x{-1.0};
  double y{-1.0};
  double area{0.0};
  cv::Rect bbox;
};

class GreenLightDetector
{
public:
  GreenLightDetector(
    int h_low,
    int s_low,
    int v_low,
    int h_high,
    int s_high,
    int v_high,
    double min_area,
    double min_circularity,
    double max_aspect_ratio_diff,
    double fallback_min_area,
    int median_kernel)
  : h_low_(h_low),
    s_low_(s_low),
    v_low_(v_low),
    h_high_(h_high),
    s_high_(s_high),
    v_high_(v_high),
    min_area_(min_area),
    min_circularity_(min_circularity),
    max_aspect_ratio_diff_(max_aspect_ratio_diff),
    fallback_min_area_(fallback_min_area),
    median_kernel_(median_kernel % 2 == 1 ? median_kernel : median_kernel + 1)
  {
    median_kernel_ = std::max(1, median_kernel_);
  }

  DetectionResult detect(const cv::Mat & rgb_image) const
  {
    DetectionResult result;
    if (rgb_image.empty()) {
      return result;
    }

    cv::Mat hsv_image;
    cv::cvtColor(rgb_image, hsv_image, cv::COLOR_RGB2HSV);

    cv::Mat mask;
    cv::inRange(
      hsv_image,
      cv::Scalar(h_low_, s_low_, v_low_),
      cv::Scalar(h_high_, s_high_, v_high_),
      mask);
    if (median_kernel_ > 1) {
      cv::medianBlur(mask, mask, median_kernel_);
    }

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    double best_area = 0.0;
    std::vector<cv::Point> best_contour;
    for (const auto & contour : contours) {
      if (!isCircularGreenTarget(contour)) {
        continue;
      }
      const double area = cv::contourArea(contour);
      if (area > best_area) {
        best_area = area;
        best_contour = contour;
      }
    }

    if (best_contour.empty()) {
      return detectSmallGreenFallback(mask);
    }

    const auto bbox = cv::boundingRect(best_contour);
    const auto moments = cv::moments(best_contour);
    double cx = bbox.x + 0.5 * bbox.width;
    double cy = bbox.y + 0.5 * bbox.height;
    if (std::abs(moments.m00) > kEpsilon) {
      cx = moments.m10 / moments.m00;
      cy = moments.m01 / moments.m00;
    }

    result.detected = true;
    result.x = cx;
    result.y = cy;
    result.area = best_area;
    result.bbox = bbox;
    return result;
  }

private:
  DetectionResult detectSmallGreenFallback(const cv::Mat & mask) const
  {
    DetectionResult result;
    std::vector<cv::Point> points;
    cv::findNonZero(mask, points);
    if (points.size() < static_cast<size_t>(std::max(1.0, fallback_min_area_))) {
      return result;
    }

    const auto bbox = cv::boundingRect(points);
    const auto moments = cv::moments(mask, true);
    double cx = bbox.x + 0.5 * bbox.width;
    double cy = bbox.y + 0.5 * bbox.height;
    if (std::abs(moments.m00) > kEpsilon) {
      cx = moments.m10 / moments.m00;
      cy = moments.m01 / moments.m00;
    }

    result.detected = true;
    result.x = cx;
    result.y = cy;
    result.area = static_cast<double>(points.size());
    result.bbox = bbox;
    return result;
  }

  bool isCircularGreenTarget(const std::vector<cv::Point> & contour) const
  {
    const double area = cv::contourArea(contour);
    if (area < min_area_) {
      return false;
    }

    const double perimeter = cv::arcLength(contour, true);
    if (perimeter <= 0.0) {
      return false;
    }

    const double circularity = 4.0 * M_PI * area / (perimeter * perimeter);
    if (circularity < min_circularity_) {
      return false;
    }

    const auto bbox = cv::boundingRect(contour);
    if (bbox.width <= 0 || bbox.height <= 0) {
      return false;
    }

    const double aspect_ratio_diff =
      std::abs(bbox.width - bbox.height) /
      static_cast<double>(std::max(bbox.width, bbox.height));
    return aspect_ratio_diff <= max_aspect_ratio_diff_;
  }

  static constexpr double kEpsilon = 1e-9;

  int h_low_{45};
  int s_low_{80};
  int v_low_{120};
  int h_high_{85};
  int s_high_{255};
  int v_high_{255};
  double min_area_{3.0};
  double min_circularity_{0.2};
  double max_aspect_ratio_diff_{0.8};
  double fallback_min_area_{1.0};
  int median_kernel_{1};
};

}  // namespace dart_guidance_cpp
