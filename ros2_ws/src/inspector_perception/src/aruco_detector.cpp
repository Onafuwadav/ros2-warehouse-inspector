// ArUco marker finding and solvePnP pose estimation using the OpenCV 4.6 contrib API

#include "inspector_perception/aruco_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace inspector_perception
{

namespace
{

// Four corners around less than this are a line (px^2)
constexpr double kMinAreaPx2 = 1.0;
// Corners found a pixel off fit within about 5 px, four points that are no square miss by far more
constexpr double kMaxErrorPx = 10.0;

}  // namespace

CameraModel makeCameraModel(
  const std::array<double, 9> & k, const std::vector<double> & distortion,
  const std::string & distortion_model)
{
  CameraModel camera;
  camera.camera_matrix = cv::Matx33d(k.data());
  camera.distortion = distortion;
  // solvePnP reads the values in plumb_bob order, which rational_polynomial extends
  static const std::set<std::string> models = {"plumb_bob", "rational_polynomial"};
  static const std::set<std::size_t> sizes = {4, 5, 8, 12, 14};
  const bool distortion_ok = distortion.empty() ||
    (models.count(distortion_model) == 1 && sizes.count(distortion.size()) == 1);
  camera.valid = k[0] > 0.0 && k[4] > 0.0 && distortion_ok;
  return camera;
}

ArucoDetector::ArucoDetector(const DetectorParams & params)
: params_(params)
{
  const int dictionary_id = dictionaryFromName(params_.dictionary);
  if (dictionary_id < 0) {
    throw std::invalid_argument("unknown ArUco dictionary '" + params_.dictionary + "'");
  }
  if (!std::isfinite(params_.marker_size_m) || params_.marker_size_m <= 0.0) {
    throw std::invalid_argument("marker_size_m must be above 0");
  }
  if (!std::isfinite(params_.min_side_px) || params_.min_side_px < 0.0) {
    throw std::invalid_argument("min_side_px must be 0 or more");
  }
  dictionary_ = cv::aruco::getPredefinedDictionary(dictionary_id);
  detector_params_ = cv::aruco::DetectorParameters::create();
  if (params_.threshold_window_min_px < 3 ||
    params_.threshold_window_min_px > detector_params_->adaptiveThreshWinSizeMax)
  {
    throw std::invalid_argument(
            "threshold_window_min_px must be from 3 to " +
            std::to_string(detector_params_->adaptiveThreshWinSizeMax));
  }
  if (params_.threshold_window_step_px < 1) {
    throw std::invalid_argument("threshold_window_step_px must be at least 1");
  }
  detector_params_->adaptiveThreshWinSizeMin = params_.threshold_window_min_px;
  detector_params_->adaptiveThreshWinSizeStep = params_.threshold_window_step_px;

  // Marker corners in its own frame (m), same order as detectMarkers returns them
  const auto h = static_cast<float>(params_.marker_size_m / 2.0);
  marker_corners_m_ = {{-h, h, 0.0F}, {h, h, 0.0F}, {h, -h, 0.0F}, {-h, -h, 0.0F}};
}

std::vector<Detection> ArucoDetector::findMarkers(const cv::Mat & image) const
{
  std::vector<Detection> detections;
  if (image.empty()) {
    return detections;
  }

  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image;
  }

  std::vector<std::vector<cv::Point2f>> corners;
  std::vector<int> ids;
  cv::aruco::detectMarkers(gray, dictionary_, corners, ids, detector_params_);

  for (std::size_t i = 0; i < ids.size(); ++i) {
    const auto & c = corners[i];
    if (c.size() != 4) {
      continue;
    }
    double shortest_px = cv::norm(c[3] - c[0]);
    for (std::size_t k = 0; k < 3; ++k) {
      shortest_px = std::min(shortest_px, static_cast<double>(cv::norm(c[k + 1] - c[k])));
    }
    if (shortest_px < params_.min_side_px) {
      continue;
    }
    Detection d;
    d.id = ids[i];
    std::copy(c.begin(), c.end(), d.corners.begin());
    detections.push_back(d);
  }
  return detections;
}

bool ArucoDetector::estimatePose(Detection & detection, const CameraModel & camera) const
{
  detection.has_pose = false;
  if (!camera.valid) {
    return false;
  }
  const cv::Mat k(camera.camera_matrix);
  const cv::Mat d(camera.distortion);
  const std::vector<cv::Point2f> image_points(detection.corners.begin(), detection.corners.end());

  // The solver fits a pose to any four points, so corners on one line have to be sorted out here
  if (!(cv::contourArea(image_points) >= kMinAreaPx2)) {
    return false;
  }

  cv::Vec3d rvec;
  cv::Vec3d tvec;
  std::vector<cv::Point2f> projected;
  try {
    // Not IPPE_SQUARE, which can call NaN or a pose several pixels off a success
    // when it sees the marker head-on
    if (!cv::solvePnP(
        marker_corners_m_, image_points, k, d, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE))
    {
      return false;
    }
    cv::projectPoints(marker_corners_m_, rvec, tvec, k, d, projected);
  } catch (const cv::Exception &) {
    return false;
  }
  double error_px = 0.0;
  for (std::size_t i = 0; i < projected.size(); ++i) {
    error_px += cv::norm(projected[i] - image_points[i]) / static_cast<double>(projected.size());
  }
  // NaN anywhere in the pose ends up in the error, and fails this check too
  if (!(error_px <= kMaxErrorPx) || tvec[2] <= 0.0) {
    return false;
  }
  detection.rvec = rvec;
  detection.tvec = tvec;
  detection.reprojection_error_px = error_px;
  detection.has_pose = true;
  return true;
}

int dictionaryFromName(const std::string & name)
{
  static const std::map<std::string, int> table = {
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},
    {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},
  };
  const auto it = table.find(name);
  return it == table.end() ? -1 : it->second;
}

cv::Vec4d rvecToQuaternion(const cv::Vec3d & rvec)
{
  const double angle = cv::norm(rvec);
  if (angle < 1e-12) {
    return {0.0, 0.0, 0.0, 1.0};
  }
  const double s = std::sin(angle / 2.0) / angle;
  return {rvec[0] * s, rvec[1] * s, rvec[2] * s, std::cos(angle / 2.0)};
}

}  // namespace inspector_perception
