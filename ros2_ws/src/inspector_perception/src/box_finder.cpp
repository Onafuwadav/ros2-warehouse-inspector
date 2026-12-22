// Box finder: top faces of the right colour and height -> box centres

#include "inspector_perception/box_finder.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace inspector_perception
{

namespace
{

// Smallest angle between two hues (deg, 0 to 180)
double hueDistance(double a_deg, double b_deg)
{
  return std::abs(std::remainder(a_deg - b_deg, 360.0));
}

void check(bool ok, const std::string & what)
{
  if (!ok) {throw std::invalid_argument("BoxFinder: " + what);}
}

}  // namespace

double hueOf(double red, double green, double blue)
{
  if (!std::isfinite(red) || !std::isfinite(green) || !std::isfinite(blue)) {
    throw std::invalid_argument("hueOf: colour values must be numbers");
  }
  const double high = std::max({red, green, blue});
  const double low = std::min({red, green, blue});
  if (low < 0.0 || high > 1.0) {
    throw std::invalid_argument("hueOf: colour values must be between 0 and 1");
  }
  if (high - low < 1e-6) {
    throw std::invalid_argument("hueOf: a grey has no hue");
  }
  double sixths = 0.0;
  if (high == red) {
    sixths = (green - blue) / (high - low);
  } else if (high == green) {
    sixths = 2.0 + (blue - red) / (high - low);
  } else {
    sixths = 4.0 + (red - green) / (high - low);
  }
  return std::fmod(sixths * 60.0 + 360.0, 360.0);
}

BoxFinder::BoxFinder(const BoxFinderParams & params)
: params_(params)
{
  check(!params.colours.empty(), "no colours to look for");
  check(params.hue_tolerance_deg > 0.0, "hue_tolerance_deg must be above 0");
  check(params.top_tolerance_m > 0.0, "top_tolerance_m must be above 0");
  check(params.min_top_px > 0, "min_top_px must be above 0");
  for (const double side : params.size_m) {
    check(side > 0.0, "box sides must be above 0");
  }
  for (std::size_t i = 0; i < params.colours.size(); ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      const auto & a = params.colours[i];
      const auto & b = params.colours[j];
      check(
        hueDistance(a.hue_deg, b.hue_deg) >= 2.0 * params.hue_tolerance_deg,
        a.name + " and " + b.name + " are too alike to tell apart");
    }
  }
}

std::vector<FoundBox> BoxFinder::find(
  const cv::Mat & bgr, const cv::Mat & depth_m, const cv::Matx33d & camera_matrix,
  const cv::Affine3d & camera_pose) const
{
  const double fx = camera_matrix(0, 0);
  const double fy = camera_matrix(1, 1);
  check(!bgr.empty() && bgr.type() == CV_8UC3, "no 8-bit BGR image");
  check(depth_m.type() == CV_32FC1 && depth_m.size() == bgr.size(), "depth does not fit the image");
  check(fx > 0.0 && fy > 0.0, "focal lengths must be above 0");

  // Float HSV keeps hue in degrees, 8-bit would round it to 2 deg
  cv::Mat hsv;
  bgr.convertTo(hsv, CV_32FC3, 1.0 / 255.0);
  cv::cvtColor(hsv, hsv, cv::COLOR_BGR2HSV);

  // One mask per colour of the pixels that lie on a box top, and where each pixel is
  const double top_z = params_.surface_z_m + params_.size_m[2];
  std::vector<cv::Mat> tops;
  for (std::size_t i = 0; i < params_.colours.size(); ++i) {
    tops.push_back(cv::Mat::zeros(bgr.size(), CV_8UC1));
  }
  cv::Mat ground(bgr.size(), CV_32FC2);
  for (int v = 0; v < bgr.rows; ++v) {
    for (int u = 0; u < bgr.cols; ++u) {
      const double depth = depth_m.at<float>(v, u);
      const auto & pixel = hsv.at<cv::Vec3f>(v, u);
      if (!std::isfinite(depth) || depth <= 0.0 || pixel[1] < params_.min_saturation ||
        pixel[2] < params_.min_value)
      {
        continue;
      }
      const cv::Vec3d in_camera(
        (u - camera_matrix(0, 2)) * depth / fx, (v - camera_matrix(1, 2)) * depth / fy, depth);
      const cv::Vec3d point = camera_pose * in_camera;
      if (std::abs(point[2] - top_z) > params_.top_tolerance_m || point[0] < params_.min_x_m) {
        continue;
      }
      ground.at<cv::Vec2f>(v, u) = cv::Vec2f(
        static_cast<float>(point[0]), static_cast<float>(point[1]));
      for (std::size_t i = 0; i < params_.colours.size(); ++i) {
        if (hueDistance(pixel[0], params_.colours[i].hue_deg) <= params_.hue_tolerance_deg) {
          tops[i].at<uchar>(v, u) = 255;
        }
      }
    }
  }

  std::vector<FoundBox> found;
  for (std::size_t i = 0; i < tops.size(); ++i) {
    cv::Mat labels;
    const int count = cv::connectedComponents(tops[i], labels, 8, CV_32S);
    std::vector<std::vector<cv::Point2f>> patches(static_cast<std::size_t>(count));
    for (int v = 0; v < labels.rows; ++v) {
      for (int u = 0; u < labels.cols; ++u) {
        // Label 0 is the background
        if (const int label = labels.at<int>(v, u); label > 0) {
          patches[static_cast<std::size_t>(label)].emplace_back(ground.at<cv::Vec2f>(v, u));
        }
      }
    }
    for (const auto & patch : patches) {
      if (static_cast<int>(patch.size()) < params_.min_top_px) {
        continue;
      }
      // Centre of the outline, since the mean leans towards the denser pixels near the camera
      const cv::RotatedRect outline = cv::minAreaRect(patch);
      const auto [short_side, long_side] = std::minmax(outline.size.width, outline.size.height);
      const auto [short_box, long_box] = std::minmax(params_.size_m[0], params_.size_m[1]);
      // A hidden or cut off top would put the centre in the wrong place
      if (short_side < 0.8 * short_box || long_side > 1.4 * long_box) {
        continue;
      }
      found.push_back(
        {params_.colours[i].name,
          cv::Vec3d(
            outline.center.x, outline.center.y,
            params_.surface_z_m + params_.size_m[2] / 2.0)});
    }
  }
  return found;
}

}  // namespace inspector_perception
