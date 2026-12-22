// Gaussian blur for fault injection, sized by one strength value in pixels

#include "inspector_perception/blur.hpp"

#include <stdexcept>
#include <string>

#include <opencv2/imgproc.hpp>

namespace inspector_perception
{

bool isValidBlurSigma(double sigma_px)
{
  // NaN fails both comparisons
  return sigma_px >= 0.0 && sigma_px <= kMaxBlurSigmaPx;
}

cv::Mat blurImage(const cv::Mat & image, double sigma_px)
{
  if (!isValidBlurSigma(sigma_px)) {
    throw std::invalid_argument(
            "sigma_px must be from 0 to " + std::to_string(static_cast<int>(kMaxBlurSigmaPx)));
  }
  if (sigma_px == 0.0 || image.empty()) {
    return image;
  }
  // Kernel size (0, 0) lets OpenCV size the kernel from sigma
  cv::Mat blurred;
  cv::GaussianBlur(image, blurred, cv::Size(0, 0), sigma_px);
  return blurred;
}

}  // namespace inspector_perception
