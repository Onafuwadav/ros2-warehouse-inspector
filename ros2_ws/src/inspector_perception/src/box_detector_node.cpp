// ROS 2 node: finds coloured boxes in the wrist camera's colour and depth images when asked

// Serves: detect_boxes, positions in base_frame
// Subscribes: image, depth_image, camera_info, only while a request is waiting for a frame

// The camera slows the simulation down, so nothing may listen to it between requests

#include <algorithm>
#include <chrono>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/core/quaternion.hpp>

#include "builtin_interfaces/msg/time.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include "inspector_interfaces/msg/box_detection.hpp"
#include "inspector_interfaces/srv/detect_boxes.hpp"
#include "inspector_perception/box_finder.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace inspector_perception
{

using inspector_interfaces::srv::DetectBoxes;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

// TF transform -> OpenCV affine
cv::Affine3d toAffine(const geometry_msgs::msg::Transform & t)
{
  const cv::Quatd q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
  return cv::Affine3d(
    q.toRotMat3x3(), cv::Vec3d(t.translation.x, t.translation.y, t.translation.z));
}

class BoxDetectorNode : public rclcpp::Node
{
public:
  BoxDetectorNode()
  : Node("box_detector"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    BoxFinderParams params;
    const auto names = declare_parameter<std::vector<std::string>>("colours");
    const auto rgb = declare_parameter<std::vector<double>>("colours_rgb");
    if (rgb.size() != 3 * names.size()) {
      throw std::invalid_argument("colours_rgb needs 3 values for each name in colours");
    }
    for (std::size_t i = 0; i < names.size(); ++i) {
      params.colours.push_back({names[i], hueOf(rgb[3 * i], rgb[3 * i + 1], rgb[3 * i + 2])});
    }
    const auto size = declare_parameter<std::vector<double>>("box_size_m");
    if (size.size() != params.size_m.size()) {
      throw std::invalid_argument("box_size_m needs width, depth and height");
    }
    std::copy(size.begin(), size.end(), params.size_m.begin());
    params.surface_z_m = declare_parameter<double>("surface_z_m");
    params.min_x_m = declare_parameter<double>("min_x_m", params.min_x_m);
    params.hue_tolerance_deg =
      declare_parameter<double>("hue_tolerance_deg", params.hue_tolerance_deg);
    params.min_saturation = declare_parameter<double>("min_saturation", params.min_saturation);
    params.min_value = declare_parameter<double>("min_value", params.min_value);
    params.top_tolerance_m = declare_parameter<double>("top_tolerance_m", params.top_tolerance_m);
    params.min_top_px = static_cast<int>(
      declare_parameter<int>("min_top_px", params.min_top_px));
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    frame_timeout_ = std::chrono::duration<double>(
      declare_parameter<double>("frame_timeout_s", 10.0));
    // Wrong settings would make every answer wrong, so fail at startup
    finder_ = std::make_unique<BoxFinder>(params);

    service_ = create_service<DetectBoxes>(
      "detect_boxes",
      [this](
        const std::shared_ptr<rmw_request_id_t> id, const std::shared_ptr<DetectBoxes::Request>) {
        waiting_.push_back({*id, now(), std::chrono::steady_clock::now() + frame_timeout_});
        if (!image_sub_) {listen();}
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {expireRequests();});
    RCLCPP_INFO(get_logger(), "Box detector ready, %zu colours", names.size());
  }

private:
  struct Request
  {
    rmw_request_id_t id;
    // Only images stamped after this show the shelf as it was when the caller asked
    rclcpp::Time asked;
    std::chrono::time_point<std::chrono::steady_clock, std::chrono::duration<double>> deadline;
  };

  void listen()
  {
    image_sub_ = create_subscription<Image>(
      "image", 5, [this](Image::ConstSharedPtr msg) {image_ = msg; onFrame();});
    depth_sub_ = create_subscription<Image>(
      "depth_image", 5, [this](Image::ConstSharedPtr msg) {depth_ = msg; onFrame();});
    info_sub_ = create_subscription<CameraInfo>(
      "camera_info", 5, [this](CameraInfo::ConstSharedPtr msg) {info_ = msg; onFrame();});
  }

  void stopListening()
  {
    image_sub_.reset();
    depth_sub_.reset();
    info_sub_.reset();
    image_.reset();
    depth_.reset();
    info_.reset();
    first_frame_.reset();
  }

  // Answers the requests older than the newest frame, once its image, depth and intrinsics are in
  void onFrame()
  {
    if (!image_ || !depth_ || !info_ || image_->header.stamp != depth_->header.stamp) {
      return;
    }
    // The first frame after Gazebo starts the camera can be dark
    if (!first_frame_) {
      first_frame_ = image_->header.stamp;
    }
    if (image_->header.stamp == *first_frame_) {
      return;
    }
    const rclcpp::Time stamp(image_->header.stamp, get_clock()->get_clock_type());
    std::vector<Request> ready;
    std::vector<Request> later;
    for (const auto & request : waiting_) {
      (request.asked < stamp ? ready : later).push_back(request);
    }
    if (ready.empty()) {
      return;
    }
    waiting_ = std::move(later);
    const auto response = detect();
    for (auto & request : ready) {
      service_->send_response(request.id, *response);
    }
    if (waiting_.empty()) {
      stopListening();
    }
  }

  std::shared_ptr<DetectBoxes::Response> detect()
  {
    auto response = std::make_shared<DetectBoxes::Response>();
    response->header.stamp = image_->header.stamp;
    response->header.frame_id = base_frame_;
    try {
      const auto colour = cv_bridge::toCvShare(image_, "bgr8");
      // cv_bridge would pass depth in millimetres on as if it were metres
      if (depth_->encoding != "32FC1") {
        throw std::invalid_argument("depth image is " + depth_->encoding + ", not 32FC1 in metres");
      }
      const auto depth = cv_bridge::toCvShare(depth_);
      const auto camera = tf_buffer_.lookupTransform(
        base_frame_, image_->header.frame_id, tf2_ros::fromMsg(image_->header.stamp),
        tf2::durationFromSec(1.0));
      const cv::Matx33d camera_matrix(info_->k.data());
      for (const auto & box : finder_->find(
          colour->image, depth->image, camera_matrix, toAffine(camera.transform)))
      {
        inspector_interfaces::msg::BoxDetection msg;
        msg.colour = box.colour;
        msg.position.x = box.centre[0];
        msg.position.y = box.centre[1];
        msg.position.z = box.centre[2];
        response->boxes.push_back(msg);
        RCLCPP_INFO(
          get_logger(), "Seen: %s box at x = %.3f m, y = %.3f m", box.colour.c_str(),
          box.centre[0], box.centre[1]);
      }
      if (response->boxes.empty()) {
        RCLCPP_INFO(get_logger(), "Found no whole box");
      }
      response->success = true;
    } catch (const std::exception & e) {
      // cv_bridge, OpenCV and TF each throw their own type
      response->message = e.what();
      RCLCPP_WARN(get_logger(), "Could not use a frame: %s", e.what());
    }
    return response;
  }

  void expireRequests()
  {
    if (waiting_.empty()) {
      return;
    }
    const auto now = std::chrono::steady_clock::now();
    std::vector<Request> alive;
    for (auto & request : waiting_) {
      if (now < request.deadline) {
        alive.push_back(request);
        continue;
      }
      DetectBoxes::Response response;
      response.message = "no camera frame arrived in time";
      RCLCPP_WARN(get_logger(), "%s", response.message.c_str());
      service_->send_response(request.id, response);
    }
    waiting_ = std::move(alive);
    if (waiting_.empty()) {
      stopListening();
    }
  }

  std::unique_ptr<BoxFinder> finder_;
  std::string base_frame_;
  std::chrono::duration<double> frame_timeout_{10.0};
  std::vector<Request> waiting_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  Image::ConstSharedPtr image_;
  Image::ConstSharedPtr depth_;
  CameraInfo::ConstSharedPtr info_;
  std::optional<builtin_interfaces::msg::Time> first_frame_;

  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Service<DetectBoxes>::SharedPtr service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace inspector_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<inspector_perception::BoxDetectorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("box_detector"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
