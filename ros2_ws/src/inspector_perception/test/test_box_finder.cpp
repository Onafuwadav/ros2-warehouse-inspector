// Unit tests for BoxFinder on images ray traced from boxes at known places

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

#include "inspector_perception/box_finder.hpp"

using inspector_perception::BoxFinder;
using inspector_perception::BoxFinderParams;
using inspector_perception::FoundBox;
using inspector_perception::hueOf;

namespace
{

constexpr double kSurfaceZ = 0.4;
constexpr double kPi = 3.14159265358979323846;
const cv::Matx33d kCamera(148.0, 0.0, 160.0, 0.0, 148.0, 120.0, 0.0, 0.0, 1.0);
const cv::Vec3b kRed(26, 26, 204);
const cv::Vec3b kGreen(38, 153, 26);
const cv::Vec3b kShelfBlue(153, 89, 64);

struct SceneBox
{
  cv::Vec3d centre;
  cv::Vec3b bgr;
  double yaw_rad = 0.0;
  cv::Vec3d size{0.04, 0.04, 0.07};
};

struct View
{
  cv::Mat bgr{240, 320, CV_8UC3, cv::Scalar(200, 200, 200)};
  cv::Mat depth{240, 320, CV_32FC1, cv::Scalar(std::numeric_limits<float>::infinity())};
};

// Camera 0.6 m up at the origin, looking along +x and pitched down (rad)
cv::Affine3d cameraPose(double pitch_rad = 0.6)
{
  const cv::Matx33d optical(0, 0, 1, -1, 0, 0, 0, -1, 0);
  const double c = std::cos(pitch_rad);
  const double s = std::sin(pitch_rad);
  const cv::Matx33d tilt(c, 0, s, 0, 1, 0, -s, 0, c);
  return cv::Affine3d(tilt * optical, cv::Vec3d(0.0, 0.0, 0.6));
}

// Ray and box -> distance along the ray to the first face it hits, infinity if it misses
double hitBox(const cv::Vec3d & origin, const cv::Vec3d & ray, const SceneBox & box)
{
  const double c = std::cos(box.yaw_rad);
  const double s = std::sin(box.yaw_rad);
  const cv::Matx33d into_box(c, s, 0, -s, c, 0, 0, 0, 1);
  const cv::Vec3d o = into_box * (origin - box.centre);
  const cv::Vec3d r = into_box * ray;
  double enter = 0.0;
  double leave = std::numeric_limits<double>::infinity();
  for (int i = 0; i < 3; ++i) {
    const double a = (-box.size[i] / 2 - o[i]) / r[i];
    const double b = (box.size[i] / 2 - o[i]) / r[i];
    enter = std::max(enter, std::min(a, b));
    leave = std::min(leave, std::max(a, b));
  }
  return enter < leave ? enter : std::numeric_limits<double>::infinity();
}

// Boxes on a blue surface -> what the camera sees; the ray has depth 1, so distance is depth
View render(const std::vector<SceneBox> & boxes, const cv::Affine3d & pose = cameraPose())
{
  View view;
  const cv::Vec3d origin = pose.translation();
  for (int v = 0; v < view.bgr.rows; ++v) {
    for (int u = 0; u < view.bgr.cols; ++u) {
      const cv::Vec3d ray = pose.rotation() * cv::Vec3d(
        (u - kCamera(0, 2)) / kCamera(0, 0), (v - kCamera(1, 2)) / kCamera(1, 1), 1.0);
      double nearest = std::numeric_limits<double>::infinity();
      if (ray[2] < 0.0) {
        nearest = (kSurfaceZ - origin[2]) / ray[2];
        view.bgr.at<cv::Vec3b>(v, u) = kShelfBlue;
      }
      for (const auto & box : boxes) {
        if (const double t = hitBox(origin, ray, box); t < nearest) {
          nearest = t;
          view.bgr.at<cv::Vec3b>(v, u) = box.bgr;
        }
      }
      view.depth.at<float>(v, u) = static_cast<float>(nearest);
    }
  }
  return view;
}

SceneBox standing(double x, double y, const cv::Vec3b & bgr, double yaw_rad = 0.0)
{
  return {cv::Vec3d(x, y, kSurfaceZ + 0.035), bgr, yaw_rad};
}

BoxFinderParams params()
{
  BoxFinderParams p;
  p.colours = {{"red", 0.0}, {"green", 126.0}};
  p.surface_z_m = kSurfaceZ;
  return p;
}

std::vector<FoundBox> findIn(
  const View & view, const BoxFinderParams & p = params(),
  const cv::Affine3d & pose = cameraPose())
{
  return BoxFinder(p).find(view.bgr, view.depth, kCamera, pose);
}

}  // namespace

TEST(HueOf, MatchesTheColourWheel)
{
  EXPECT_NEAR(hueOf(1.0, 0.0, 0.0), 0.0, 1e-9);
  EXPECT_NEAR(hueOf(1.0, 1.0, 0.0), 60.0, 1e-9);
  EXPECT_NEAR(hueOf(0.0, 0.5, 0.0), 120.0, 1e-9);
  EXPECT_NEAR(hueOf(0.0, 0.0, 0.2), 240.0, 1e-9);
  // Just below red, which must wrap round instead of going negative
  EXPECT_NEAR(hueOf(1.0, 0.0, 0.5), 330.0, 1e-9);
}

TEST(HueOf, RejectsGreyAndOutOfRange)
{
  EXPECT_THROW(hueOf(0.5, 0.5, 0.5), std::invalid_argument);
  EXPECT_THROW(hueOf(-0.1, 0.5, 0.5), std::invalid_argument);
  EXPECT_THROW(hueOf(1.0, 0.5, 1.1), std::invalid_argument);
  // Whether min and max pass NaN on depends on where it stands
  EXPECT_THROW(hueOf(std::nan(""), 0.5, 0.2), std::invalid_argument);
  EXPECT_THROW(hueOf(0.5, std::nan(""), 0.2), std::invalid_argument);
  EXPECT_THROW(hueOf(0.5, 0.2, std::nan("")), std::invalid_argument);
}

TEST(BoxFinder, FindsTheCentreOfEachBoxAndItsColour)
{
  const auto found = findIn(render({standing(0.35, 0.10, kRed), standing(0.40, -0.12, kGreen)}));
  ASSERT_EQ(found.size(), 2U);
  EXPECT_EQ(found[0].colour, "red");
  EXPECT_NEAR(found[0].centre[0], 0.35, 0.004);
  EXPECT_NEAR(found[0].centre[1], 0.10, 0.004);
  EXPECT_NEAR(found[0].centre[2], 0.435, 1e-9);
  EXPECT_EQ(found[1].colour, "green");
  EXPECT_NEAR(found[1].centre[0], 0.40, 0.004);
  EXPECT_NEAR(found[1].centre[1], -0.12, 0.004);
}

TEST(BoxFinder, CentreHoldsForATurnedBox)
{
  const auto found = findIn(render({standing(0.37, 0.05, kRed, kPi / 5.0)}));
  ASSERT_EQ(found.size(), 1U);
  EXPECT_NEAR(found[0].centre[0], 0.37, 0.004);
  EXPECT_NEAR(found[0].centre[1], 0.05, 0.004);
}

TEST(BoxFinder, SeparatesTwoBoxesOfOneColour)
{
  const auto found = findIn(render({standing(0.37, 0.05, kRed), standing(0.37, -0.05, kRed)}));
  EXPECT_EQ(found.size(), 2U);
}

TEST(BoxFinder, EmptyShelfGivesNothing)
{
  EXPECT_TRUE(findIn(render({})).empty());
}

TEST(BoxFinder, IgnoresColoursItWasNotGiven)
{
  EXPECT_TRUE(findIn(render({standing(0.37, 0.0, cv::Vec3b(180, 26, 153))})).empty());
}

TEST(BoxFinder, IgnoresABoxHeldAboveTheSurface)
{
  auto held = standing(0.37, 0.0, kRed);
  held.centre[2] += 0.05;
  EXPECT_TRUE(findIn(render({held})).empty());
}

TEST(BoxFinder, IgnoresAnythingNearerThanTheShelf)
{
  auto p = params();
  p.min_x_m = 0.36;
  const auto found = findIn(render({standing(0.32, 0.1, kRed), standing(0.40, 0.0, kRed)}), p);
  ASSERT_EQ(found.size(), 1U);
  EXPECT_NEAR(found[0].centre[0], 0.40, 0.004);
}

TEST(BoxFinder, IgnoresTopsOfTheWrongSize)
{
  auto large = standing(0.37, 0.0, kRed);
  large.size = {0.09, 0.09, 0.07};
  EXPECT_TRUE(findIn(render({large})).empty());
}

TEST(BoxFinder, SkipsATopThatIsMostlyHidden)
{
  auto view = render({standing(0.37, 0.0, kRed)});
  // Left half of the image, which cuts the centred box in two
  view.depth.colRange(0, 160).setTo(std::numeric_limits<float>::infinity());
  view.bgr.colRange(0, 160).setTo(cv::Scalar(200, 200, 200));
  EXPECT_TRUE(findIn(view).empty());
}

TEST(BoxFinder, DepthWithoutAReadingIsSkipped)
{
  auto view = render({standing(0.37, 0.0, kRed)});
  view.depth.setTo(std::numeric_limits<float>::quiet_NaN());
  EXPECT_TRUE(findIn(view).empty());
}

TEST(BoxFinder, SkipsATopWithAThirdHidden)
{
  auto view = render({standing(0.37, 0.0, kRed)});
  // The box spans about 16 px around column 160
  view.depth.colRange(0, 156).setTo(std::numeric_limits<float>::infinity());
  EXPECT_TRUE(findIn(view).empty());
}

TEST(BoxFinder, SeesBoxesAtTheEndsOfTheArmsReach)
{
  // Wrist camera in the look pose, seen from the robot's base
  const cv::Affine3d pose(cameraPose().rotation(), cv::Vec3d(0.164, 0.0, 0.625));
  for (const double y : {-0.24, 0.24}) {
    const auto found = findIn(render({standing(0.34, y, kRed)}, pose), params(), pose);
    ASSERT_EQ(found.size(), 1u) << "y = " << y;
    EXPECT_NEAR(found[0].centre[0], 0.34, 0.004);
    EXPECT_NEAR(found[0].centre[1], y, 0.004);
  }
}

TEST(BoxFinder, RejectsImagesThatDoNotFitTogether)
{
  const auto view = render({standing(0.37, 0.0, kRed)});
  const BoxFinder finder(params());
  const auto find = [&](const cv::Mat & bgr, const cv::Mat & depth, const cv::Matx33d & camera) {
      return finder.find(bgr, depth, camera, cameraPose());
    };
  cv::Mat millimetres;
  view.depth.convertTo(millimetres, CV_16UC1, 1000.0);
  EXPECT_THROW(find(cv::Mat(), view.depth, kCamera), std::invalid_argument);
  EXPECT_THROW(find(view.bgr, cv::Mat(), kCamera), std::invalid_argument);
  EXPECT_THROW(find(view.bgr, millimetres, kCamera), std::invalid_argument);
  EXPECT_THROW(find(view.bgr, view.depth.colRange(0, 100), kCamera), std::invalid_argument);
  EXPECT_THROW(find(view.bgr, view.depth, cv::Matx33d::zeros()), std::invalid_argument);
}

TEST(BoxFinder, RejectsSettingsThatCannotWork)
{
  auto p = params();
  p.colours.clear();
  EXPECT_THROW(BoxFinder{p}, std::invalid_argument);
  p = params();
  // 350 and 0 are 10 deg apart across the wrap
  p.colours = {{"red", 0.0}, {"crimson", 350.0}};
  EXPECT_THROW(BoxFinder{p}, std::invalid_argument);
  p = params();
  p.size_m[1] = 0.0;
  EXPECT_THROW(BoxFinder{p}, std::invalid_argument);
  p = params();
  p.min_top_px = 0;
  EXPECT_THROW(BoxFinder{p}, std::invalid_argument);
}
