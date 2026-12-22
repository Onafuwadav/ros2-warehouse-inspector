// Unit tests for the fault injection blur on small images with known brightness

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include <opencv2/core.hpp>

#include "inspector_perception/blur.hpp"

using inspector_perception::blurImage;
using inspector_perception::isValidBlurSigma;
using inspector_perception::kMaxBlurSigmaPx;

namespace
{

// Black left half, white right half
cv::Mat stepEdge()
{
  cv::Mat image(64, 64, CV_8UC1, cv::Scalar(0));
  image.colRange(32, 64).setTo(255);
  return image;
}

}  // namespace

TEST(Blur, SigmaLimits)
{
  EXPECT_TRUE(isValidBlurSigma(0.0));
  EXPECT_TRUE(isValidBlurSigma(kMaxBlurSigmaPx));
  EXPECT_FALSE(isValidBlurSigma(-0.1));
  EXPECT_FALSE(isValidBlurSigma(kMaxBlurSigmaPx + 0.1));
  EXPECT_FALSE(isValidBlurSigma(std::nan("")));
}

TEST(Blur, InvalidSigmaThrows)
{
  EXPECT_THROW(blurImage(stepEdge(), -1.0), std::invalid_argument);
}

TEST(Blur, ZeroSigmaKeepsImage)
{
  EXPECT_EQ(cv::norm(blurImage(stepEdge(), 0.0), stepEdge(), cv::NORM_INF), 0.0);
}

TEST(Blur, EmptyImageStaysEmpty)
{
  EXPECT_TRUE(blurImage(cv::Mat{}, 2.0).empty());
}

TEST(Blur, SmoothsEdgeAndKeepsFlatAreas)
{
  const auto blurred = blurImage(stepEdge(), 2.0);
  // 2.5 px is 1.25 sigma from the edge, where the Gaussian integral gives 10.6 % and 89.4 %
  EXPECT_NEAR(blurred.at<uchar>(32, 29), 255 * 0.106, 6);
  EXPECT_NEAR(blurred.at<uchar>(32, 34), 255 * 0.894, 6);
  EXPECT_EQ(blurred.at<uchar>(32, 5), 0);
  EXPECT_EQ(blurred.at<uchar>(32, 58), 255);
}
