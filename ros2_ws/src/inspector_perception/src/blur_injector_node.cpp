// ROS 2 node: republishes camera images with Gaussian blur to test BLURRY results on purpose

// Subscribes: image_in
// Publishes: image_out
// Parameter sigma_px: blur strength in pixels, 0 passes images through, can be changed live

#include <exception>
#include <memory>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "inspector_perception/blur.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace inspector_perception
{

class BlurInjectorNode : public rclcpp::Node
{
public:
  BlurInjectorNode()
  : Node("blur_injector")
  {
    // Registered before declaring so a bad launch value is rejected like a bad live one
    check_cb_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "sigma_px" && !isValidBlurSigma(p.as_double())) {
            result.successful = false;
            result.reason =
            "sigma_px must be from 0 to " + std::to_string(static_cast<int>(kMaxBlurSigmaPx));
          }
        }
        return result;
      });
    sigma_px_ = declare_parameter<double>("sigma_px", 0.0);
    apply_cb_ = add_post_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        for (const auto & p : params) {
          if (p.get_name() == "sigma_px") {
            sigma_px_ = p.as_double();
            RCLCPP_INFO(get_logger(), "Blur sigma set to %.2f px", sigma_px_);
          }
        }
      });

    // Reliable QoS, since best effort lost most of these large images on a busy machine
    pub_ = create_publisher<sensor_msgs::msg::Image>("image_out", rclcpp::QoS(5));
    sub_ = create_subscription<sensor_msgs::msg::Image>(
      "image_in", rclcpp::QoS(5),
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onImage(msg);});
    RCLCPP_INFO(get_logger(), "Blur injector ready (sigma %.2f px)", sigma_px_);
  }

private:
  void onImage(sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (sigma_px_ == 0.0) {
      pub_->publish(*msg);
      return;
    }
    try {
      const auto in = cv_bridge::toCvShare(msg);
      const cv_bridge::CvImage out(in->header, in->encoding, blurImage(in->image, sigma_px_));
      pub_->publish(*out.toImageMsg());
    } catch (const std::exception & e) {
      // cv_bridge rejects a malformed message and OpenCV an encoding it cannot blur
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Dropped a frame: %s", e.what());
    }
  }

  double sigma_px_{0.0};
  OnSetParametersCallbackHandle::SharedPtr check_cb_;
  PostSetParametersCallbackHandle::SharedPtr apply_cb_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

}  // namespace inspector_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<inspector_perception::BlurInjectorNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("blur_injector"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
