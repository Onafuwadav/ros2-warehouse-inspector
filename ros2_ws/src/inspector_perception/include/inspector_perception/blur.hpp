// Gaussian blur used for fault injection, kept free of ROS so gtest can run it

#ifndef INSPECTOR_PERCEPTION__BLUR_HPP_
#define INSPECTOR_PERCEPTION__BLUR_HPP_

#include <opencv2/core.hpp>

namespace inspector_perception
{

// Kernel size grows with sigma, so an unbounded value could stall the node
constexpr double kMaxBlurSigmaPx = 50.0;

// Blur strength in px -> true if it is a number from 0 to kMaxBlurSigmaPx
bool isValidBlurSigma(double sigma_px);

// Image and blur strength in px -> blurred copy; 0 returns the image unchanged
// Throws std::invalid_argument if sigma_px is not valid
cv::Mat blurImage(const cv::Mat & image, double sigma_px);

}  // namespace inspector_perception

#endif  // INSPECTOR_PERCEPTION__BLUR_HPP_
