// ArUco marker finding and pose estimation on cv::Mat images, kept free of ROS so gtest can run it

#ifndef INSPECTOR_PERCEPTION__ARUCO_DETECTOR_HPP_
#define INSPECTOR_PERCEPTION__ARUCO_DETECTOR_HPP_

#include <array>
#include <string>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/core.hpp>

namespace inspector_perception
{

// Pinhole intrinsics (px) and distortion coefficients; Gazebo cameras have zero distortion
struct CameraModel
{
  cv::Matx33d camera_matrix = cv::Matx33d::eye();
  std::vector<double> distortion;
  bool valid = false;
};

// Row-major 3x3 intrinsics, distortion and model name of a CameraInfo message -> CameraModel
// valid is false if a focal length is not positive or solvePnP cannot use the distortion
CameraModel makeCameraModel(
  const std::array<double, 9> & k, const std::vector<double> & distortion,
  const std::string & distortion_model);

struct Detection
{
  int id = -1;
  // Corner pixels clockwise from the marker's top-left, the order detectMarkers returns
  std::array<cv::Point2f, 4> corners;
  // Marker pose in the camera optical frame (m), rvec is axis-angle
  cv::Vec3d rvec{0.0, 0.0, 0.0};
  cv::Vec3d tvec{0.0, 0.0, 0.0};
  bool has_pose = false;
  double reprojection_error_px = 0.0;
};

struct DetectorParams
{
  std::string dictionary = "DICT_4X4_50";
  // Side of the black square (m), sets the scale of the recovered distance
  double marker_size_m = 0.15;
  // Markers with any side shorter than this are too far away to trust
  double min_side_px = 12.0;
  // Neighbourhoods used to split black from white: this size, then larger by the step up to 23 px
  int threshold_window_min_px = 7;
  int threshold_window_step_px = 8;
};

class ArucoDetector
{
public:
  // Builds a detector for params.dictionary
  // Throws std::invalid_argument for an unknown dictionary or a number out of range
  explicit ArucoDetector(const DetectorParams & params);

  // 8-bit gray or BGR image -> markers found, ids and corners only; empty image gives none
  std::vector<Detection> findMarkers(const cv::Mat & image) const;

  // Marker corners and camera -> fills pose and reprojection error in detection, returns true
  // Returns false and leaves has_pose false if the camera is invalid or no pose fits the corners
  bool estimatePose(Detection & detection, const CameraModel & camera) const;

  const DetectorParams & params() const {return params_;}

private:
  DetectorParams params_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;
  std::vector<cv::Point3f> marker_corners_m_;
};

// OpenCV dictionary name such as "DICT_4X4_50" -> its enum value, or -1 if unknown
int dictionaryFromName(const std::string & name);

// Axis-angle rotation -> quaternion as (x, y, z, w)
cv::Vec4d rvecToQuaternion(const cv::Vec3d & rvec);

}  // namespace inspector_perception

#endif  // INSPECTOR_PERCEPTION__ARUCO_DETECTOR_HPP_
