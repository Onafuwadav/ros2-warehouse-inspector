// ROS 2 node: camera image + camera_info in, MarkerDetectionArray with marker poses out

// Subscribes: image, camera_info (relative names, remapped in inspection.launch.py)
// Publishes: detections, ~/debug_image (markers drawn, only when publish_debug_image is true)

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "inspector_interfaces/msg/marker_detection.hpp"
#include "inspector_interfaces/msg/marker_detection_array.hpp"
#include "inspector_perception/aruco_detector.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace inspector_perception
{

using Clock = std::chrono::steady_clock;

// Time since start in ms, for the latency fields in MarkerDetectionArray
float elapsedMs(const Clock::time_point & start)
{
  return std::chrono::duration<float, std::milli>(Clock::now() - start).count();
}

class ArucoDetectorNode : public rclcpp::Node
{
public:
  ArucoDetectorNode()
  : Node("aruco_detector")
  {
    DetectorParams params;
    params.dictionary = declare_parameter<std::string>("dictionary", params.dictionary);
    params.marker_size_m = declare_parameter<double>("marker_size_m", params.marker_size_m);
    params.min_side_px = declare_parameter<double>("min_side_px", params.min_side_px);
    params.threshold_window_min_px = static_cast<int>(
      declare_parameter<int>("threshold_window_min_px", params.threshold_window_min_px));
    params.threshold_window_step_px = static_cast<int>(
      declare_parameter<int>("threshold_window_step_px", params.threshold_window_step_px));
    publish_debug_ = declare_parameter<bool>("publish_debug_image", false);

    // A bad dictionary or size would make every result wrong, so fail at startup
    detector_ = std::make_unique<ArucoDetector>(params);

    // Reliable QoS, since best effort lost most of these large images on a busy machine
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "image", rclcpp::QoS(5),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onImage(msg);});
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {onCameraInfo(msg);});

    detections_pub_ =
      create_publisher<inspector_interfaces::msg::MarkerDetectionArray>("detections", 10);
    if (publish_debug_) {
      debug_pub_ = create_publisher<sensor_msgs::msg::Image>("~/debug_image", 1);
    }

    RCLCPP_INFO(
      get_logger(), "ArUco detector ready (%s, %.3f m markers)", params.dictionary.c_str(),
      params.marker_size_m);
  }

private:
  void onCameraInfo(sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
  {
    const auto camera = makeCameraModel(msg->k, msg->d, msg->distortion_model);
    if (!camera.valid) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Ignoring camera_info with fx=%.1f px, fy=%.1f px and %zu '%s' distortion values",
        msg->k[0], msg->k[4], msg->d.size(), msg->distortion_model.c_str());
      return;
    }
    if (!camera_.valid) {
      RCLCPP_INFO(get_logger(), "Camera intrinsics received (fx=%.1f px)", msg->k[0]);
    }
    camera_ = camera;
  }

  void onImage(sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    const auto start = Clock::now();
    cv_bridge::CvImageConstPtr cv_image;
    try {
      cv_image = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const std::exception & e) {
      // cv_bridge rejects a malformed message and OpenCV throws its own type if it cannot convert
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropped a frame: %s", e.what());
      return;
    }
    // Publishing no markers for it would make the mission restart its count
    if (cv_image->image.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropped an empty image");
      return;
    }

    const auto detect_start = Clock::now();
    auto detections = detector_->findMarkers(cv_image->image);
    const float detect_ms = elapsedMs(detect_start);

    const auto pose_start = Clock::now();
    for (auto & d : detections) {
      detector_->estimatePose(d, camera_);
    }
    const float pose_ms = elapsedMs(pose_start);

    inspector_interfaces::msg::MarkerDetectionArray out;
    // Image stamp and optical frame id let the mission look up where the robot was for this frame
    out.header = msg->header;
    for (const auto & d : detections) {
      out.detections.push_back(toMsg(d));
    }
    out.detect_time_ms = detect_ms;
    out.pose_time_ms = pose_ms;
    out.processing_time_ms = elapsedMs(start);
    detections_pub_->publish(out);

    if (debug_pub_ && debug_pub_->get_subscription_count() > 0) {
      publishDebugImage(*cv_image, detections);
    }
  }

  static inspector_interfaces::msg::MarkerDetection toMsg(const Detection & d)
  {
    inspector_interfaces::msg::MarkerDetection m;
    m.marker_id = d.id;
    for (std::size_t k = 0; k < 4; ++k) {
      m.corners_px[2 * k] = d.corners[k].x;
      m.corners_px[2 * k + 1] = d.corners[k].y;
    }
    if (!d.has_pose) {
      m.distance_m = -1.0F;
      m.pose.orientation.w = 1.0;
      return m;
    }
    m.pose.position.x = d.tvec[0];
    m.pose.position.y = d.tvec[1];
    m.pose.position.z = d.tvec[2];
    const auto q = rvecToQuaternion(d.rvec);
    m.pose.orientation.x = q[0];
    m.pose.orientation.y = q[1];
    m.pose.orientation.z = q[2];
    m.pose.orientation.w = q[3];
    m.distance_m = static_cast<float>(cv::norm(d.tvec));
    m.reprojection_error_px = static_cast<float>(d.reprojection_error_px);
    return m;
  }

  void publishDebugImage(const cv_bridge::CvImage & source, const std::vector<Detection> & found)
  {
    cv_bridge::CvImage debug(source.header, "bgr8", source.image.clone());
    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    for (const auto & d : found) {
      corners.emplace_back(d.corners.begin(), d.corners.end());
      ids.push_back(d.id);
    }
    cv::aruco::drawDetectedMarkers(debug.image, corners, ids);
    const cv::Mat k(camera_.camera_matrix);
    const cv::Mat dist(camera_.distortion);
    const auto axis_m = static_cast<float>(detector_->params().marker_size_m / 2.0);
    for (const auto & d : found) {
      if (d.has_pose) {
        cv::drawFrameAxes(debug.image, k, dist, d.rvec, d.tvec, axis_m);
      }
    }
    debug_pub_->publish(*debug.toImageMsg());
  }

  std::unique_ptr<ArucoDetector> detector_;
  CameraModel camera_;
  bool publish_debug_{false};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Publisher<inspector_interfaces::msg::MarkerDetectionArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_pub_;
};

}  // namespace inspector_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<inspector_perception::ArucoDetectorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("aruco_detector"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
