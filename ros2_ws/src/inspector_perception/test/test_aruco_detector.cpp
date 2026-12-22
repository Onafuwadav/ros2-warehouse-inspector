// Unit tests for ArucoDetector on synthetic marker images and a known pinhole camera

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "inspector_perception/aruco_detector.hpp"

using inspector_perception::ArucoDetector;
using inspector_perception::CameraModel;
using inspector_perception::Detection;
using inspector_perception::DetectorParams;
using inspector_perception::makeCameraModel;

namespace
{

constexpr int kWidthPx = 640;
constexpr int kHeightPx = 480;
constexpr double kFocalPx = 500.0;

// White canvas with marker id drawn side_px wide, its top-left corner at (left_px, top_px)
cv::Mat syntheticMarker(int id, int side_px, int left_px, int top_px)
{
  const auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
  cv::Mat marker;
  cv::aruco::drawMarker(dict, id, side_px, marker, 1);
  cv::Mat canvas(kHeightPx, kWidthPx, CV_8UC1, cv::Scalar(255));
  marker.copyTo(canvas(cv::Rect(left_px, top_px, side_px, side_px)));
  return canvas;
}

cv::Mat centredMarker(int id, int side_px)
{
  return syntheticMarker(id, side_px, (kWidthPx - side_px) / 2, (kHeightPx - side_px) / 2);
}

CameraModel pinholeCamera()
{
  return makeCameraModel(
    {kFocalPx, 0, kWidthPx / 2.0, 0, kFocalPx, kHeightPx / 2.0, 0, 0, 1}, {0, 0, 0, 0, 0},
    "plumb_bob");
}

}  // namespace

TEST(Dictionary, KnownNameMapsToOpenCvEnum)
{
  EXPECT_EQ(inspector_perception::dictionaryFromName("DICT_4X4_50"), cv::aruco::DICT_4X4_50);
  EXPECT_EQ(inspector_perception::dictionaryFromName("DICT_6X6_50"), cv::aruco::DICT_6X6_50);
  EXPECT_EQ(inspector_perception::dictionaryFromName("not_a_dictionary"), -1);
  EXPECT_EQ(inspector_perception::dictionaryFromName(""), -1);
}

TEST(Detector, RejectsBadParams)
{
  DetectorParams bad_dict;
  bad_dict.dictionary = "DICT_UNKNOWN";
  EXPECT_THROW(ArucoDetector{bad_dict}, std::invalid_argument);

  DetectorParams zero_size;
  zero_size.marker_size_m = 0.0;
  EXPECT_THROW(ArucoDetector{zero_size}, std::invalid_argument);

  DetectorParams negative_size;
  negative_size.marker_size_m = -0.15;
  EXPECT_THROW(ArucoDetector{negative_size}, std::invalid_argument);

  DetectorParams endless_size;
  endless_size.marker_size_m = std::numeric_limits<double>::infinity();
  EXPECT_THROW(ArucoDetector{endless_size}, std::invalid_argument);

  DetectorParams negative_limit;
  negative_limit.min_side_px = -1.0;
  EXPECT_THROW(ArucoDetector{negative_limit}, std::invalid_argument);

  DetectorParams unset_limit;
  unset_limit.min_side_px = std::nan("");
  EXPECT_THROW(ArucoDetector{unset_limit}, std::invalid_argument);

  // OpenCV grows the window from this size up to 23 px
  for (const int window_px : {2, 24}) {
    DetectorParams bad_window;
    bad_window.threshold_window_min_px = window_px;
    EXPECT_THROW(ArucoDetector{bad_window}, std::invalid_argument) << window_px;
  }

  DetectorParams no_step;
  no_step.threshold_window_step_px = 0;
  EXPECT_THROW(ArucoDetector{no_step}, std::invalid_argument);
}

TEST(Detector, EmptyAndBlankImagesHaveNoMarkers)
{
  ArucoDetector detector(DetectorParams{});
  EXPECT_TRUE(detector.findMarkers(cv::Mat{}).empty());
  const cv::Mat blank(kHeightPx, kWidthPx, CV_8UC3, cv::Scalar(255, 255, 255));
  EXPECT_TRUE(detector.findMarkers(blank).empty());
}

TEST(Detector, FindsMarkerIdAndCornersInGrayAndColour)
{
  ArucoDetector detector(DetectorParams{});
  const cv::Mat gray = syntheticMarker(7, 200, 100, 120);
  cv::Mat colour;
  cv::cvtColor(gray, colour, cv::COLOR_GRAY2BGR);

  for (const auto & image : {gray, colour}) {
    const auto found = detector.findMarkers(image);
    ASSERT_EQ(found.size(), 1u);
    EXPECT_EQ(found[0].id, 7);
    // Top-left corner comes first, within a pixel of where the marker was drawn
    EXPECT_NEAR(found[0].corners[0].x, 100.0, 1.0);
    EXPECT_NEAR(found[0].corners[0].y, 120.0, 1.0);
    EXPECT_NEAR(found[0].corners[2].x, 300.0, 1.5);
    EXPECT_NEAR(found[0].corners[2].y, 320.0, 1.5);
    EXPECT_FALSE(found[0].has_pose);
  }
}

TEST(Detector, MarkersBelowMinimumSideAreDropped)
{
  DetectorParams params;
  params.min_side_px = 100.0;
  ArucoDetector detector(params);
  EXPECT_TRUE(detector.findMarkers(centredMarker(3, 60)).empty());
  EXPECT_EQ(detector.findMarkers(centredMarker(3, 120)).size(), 1u);
}

TEST(Detector, ReadsMarkersThroughNoiseSpecks)
{
  DetectorParams opencv_defaults;
  opencv_defaults.threshold_window_min_px = 3;
  opencv_defaults.threshold_window_step_px = 10;
  const ArucoDetector detector(DetectorParams{});
  const ArucoDetector small_window(opencv_defaults);

  // Marker on a light plate against a darker shelf, sized and shaded like in the warehouse
  cv::Mat clean(kHeightPx, kWidthPx, CV_8UC1, cv::Scalar(90));
  const cv::Rect plate((kWidthPx - 154) / 2, (kHeightPx - 154) / 2, 154, 154);
  clean(plate).setTo(160);
  clean.setTo(0, centredMarker(3, 116) == 0);

  constexpr int kImages = 60;
  int read = 0;
  int read_by_small_window = 0;
  cv::RNG rng(1);
  for (int i = 0; i < kImages; ++i) {
    // 5 % of the pixels become up to 100 grey levels brighter
    cv::Mat image = clean.clone();
    cv::Mat chance(image.size(), CV_32F);
    cv::Mat specks(image.size(), CV_8U);
    rng.fill(chance, cv::RNG::UNIFORM, 0.0, 1.0);
    rng.fill(specks, cv::RNG::UNIFORM, 1, 100);
    cv::add(image, specks, image, chance < 0.05);
    read += detector.findMarkers(image).size() == 1 ? 1 : 0;
    read_by_small_window += small_window.findMarkers(image).size() == 1 ? 1 : 0;
  }
  EXPECT_EQ(read, kImages);
  EXPECT_LT(read_by_small_window, kImages);
}

TEST(Camera, KeepsIntrinsicsInRowOrder)
{
  const auto camera = makeCameraModel({500, 0, 320, 0, 510, 240, 0, 0, 1}, {}, "");
  EXPECT_TRUE(camera.valid);
  EXPECT_DOUBLE_EQ(camera.camera_matrix(0, 2), 320.0);
  EXPECT_DOUBLE_EQ(camera.camera_matrix(1, 1), 510.0);
}

TEST(Camera, RejectsBadIntrinsics)
{
  EXPECT_FALSE(makeCameraModel({0, 0, 320, 0, 500, 240, 0, 0, 1}, {}, "").valid);
  EXPECT_FALSE(makeCameraModel({500, 0, 320, 0, -500, 240, 0, 0, 1}, {}, "").valid);
}

TEST(Camera, OnlyAcceptsDistortionSolvePnpCanRead)
{
  const std::array<double, 9> k = {500, 0, 320, 0, 500, 240, 0, 0, 1};
  const std::vector<double> five(5, 0.0);
  EXPECT_TRUE(makeCameraModel(k, five, "plumb_bob").valid);
  EXPECT_TRUE(makeCameraModel(k, std::vector<double>(8, 0.0), "rational_polynomial").valid);
  EXPECT_FALSE(makeCameraModel(k, std::vector<double>(3, 0.0), "plumb_bob").valid);
  EXPECT_FALSE(makeCameraModel(k, five, "equidistant").valid);
  EXPECT_FALSE(makeCameraModel(k, five, "").valid);
}

TEST(Pose, InvalidCameraGivesNoPose)
{
  ArucoDetector detector(DetectorParams{});
  auto found = detector.findMarkers(centredMarker(1, 150));
  ASSERT_EQ(found.size(), 1u);
  EXPECT_FALSE(detector.estimatePose(found[0], CameraModel{}));
  EXPECT_FALSE(found[0].has_pose);
}

TEST(Pose, UnsupportedDistortionSizeGivesNoPose)
{
  ArucoDetector detector(DetectorParams{});
  auto found = detector.findMarkers(centredMarker(1, 150));
  ASSERT_EQ(found.size(), 1u);
  auto camera = pinholeCamera();
  camera.distortion = {0, 0, 0};
  EXPECT_FALSE(detector.estimatePose(found[0], camera));
  EXPECT_FALSE(found[0].has_pose);
}

TEST(Pose, CornersWithoutAnAreaGiveNoPose)
{
  ArucoDetector detector(DetectorParams{});
  Detection on_one_point;
  on_one_point.corners.fill({320.0F, 240.0F});
  EXPECT_FALSE(detector.estimatePose(on_one_point, pinholeCamera()));
  EXPECT_FALSE(on_one_point.has_pose);

  Detection on_one_line;
  on_one_line.corners = {{{100.0F, 240.0F}, {200.0F, 240.0F}, {300.0F, 240.0F}, {400.0F, 240.0F}}};
  EXPECT_FALSE(detector.estimatePose(on_one_line, pinholeCamera()));
  EXPECT_FALSE(on_one_line.has_pose);

  // Rounding gives this line an area just above 0
  Detection on_a_slanted_line;
  for (int i = 0; i < 4; ++i) {
    on_a_slanted_line.corners[i] = {100.1F + 33.7F * i, 50.3F + 21.9F * i};
  }
  EXPECT_FALSE(detector.estimatePose(on_a_slanted_line, pinholeCamera()));
}

TEST(Pose, CornersThatAreNoSquareGiveNoPose)
{
  ArucoDetector detector(DetectorParams{});
  Detection not_a_number;
  not_a_number.corners = {{{100.0F, 100.0F}, {200.0F, 100.0F}, {200.0F, 200.0F}, {NAN, 200.0F}}};
  EXPECT_FALSE(detector.estimatePose(not_a_number, pinholeCamera()));

  // Two sides cross, and the triangles beside the crossing differ in size
  Detection crossed;
  crossed.corners = {{{100.0F, 100.0F}, {300.0F, 100.0F}, {150.0F, 300.0F}, {200.0F, 300.0F}}};
  EXPECT_FALSE(detector.estimatePose(crossed, pinholeCamera()));
  EXPECT_FALSE(crossed.has_pose);
  EXPECT_EQ(crossed.tvec, cv::Vec3d(0.0, 0.0, 0.0));
}

TEST(Pose, MarkerFacingCameraIsHalfTurnAboutX)
{
  // Marker axes are x right, y up, z towards the viewer; camera axes are x right, y down, z away
  ArucoDetector detector(DetectorParams{});
  auto found = detector.findMarkers(centredMarker(1, 150));
  ASSERT_EQ(found.size(), 1u);
  ASSERT_TRUE(detector.estimatePose(found[0], pinholeCamera()));
  cv::Matx33d rotation;
  cv::Rodrigues(found[0].rvec, rotation);
  const cv::Matx33d expected(1, 0, 0, 0, -1, 0, 0, 0, -1);
  EXPECT_LT(cv::norm(rotation - expected), 0.02);
}

TEST(Pose, DistanceFollowsPinholeModel)
{
  // A 0.15 m marker drawn 150 px wide with f = 500 px is 500 * 0.15 / 150 = 0.5 m straight ahead
  ArucoDetector detector(DetectorParams{});
  auto found = detector.findMarkers(centredMarker(1, 150));
  ASSERT_EQ(found.size(), 1u);
  ASSERT_TRUE(detector.estimatePose(found[0], pinholeCamera()));
  EXPECT_NEAR(found[0].tvec[2], 0.5, 0.01);
  EXPECT_NEAR(found[0].tvec[0], 0.0, 0.005);
  EXPECT_NEAR(found[0].tvec[1], 0.0, 0.005);
  EXPECT_LT(found[0].reprojection_error_px, 1.0);
}

TEST(Pose, PerfectSquareInTheImageHasAnExactPose)
{
  const auto camera = makeCameraModel({554, 0, 320, 0, 554, 240, 0, 0, 1}, {}, "");
  // Left, top and side (px) of squares that some solvers answer with NaN or a pose 9 px off
  const std::vector<std::array<float, 3>> squares = {
    {376, 131, 157}, {261, 57, 168}, {307, 20, 196}};
  for (const auto & [left, top, side] : squares) {
    Detection d;
    d.corners = {{
      {left, top}, {left + side, top}, {left + side, top + side}, {left, top + side}}};
    ASSERT_TRUE(ArucoDetector(DetectorParams{}).estimatePose(d, camera)) << "side " << side;
    const double depth_m = 0.15 * 554.0 / side;
    EXPECT_NEAR(d.tvec[0], (left + side / 2.0 - 320.0) / 554.0 * depth_m, 1e-3);
    EXPECT_NEAR(d.tvec[1], (top + side / 2.0 - 240.0) / 554.0 * depth_m, 1e-3);
    EXPECT_NEAR(d.tvec[2], depth_m, 1e-3);
    EXPECT_LT(d.reprojection_error_px, 0.1);
  }
}

TEST(Pose, OffCentreMarkerGivesLateralOffset)
{
  // Centre 100 px right of the image centre at 0.5 m is 100 * 0.5 / 500 = 0.1 m along optical +x
  ArucoDetector detector(DetectorParams{});
  const int side_px = 150;
  const int left_px = (kWidthPx - side_px) / 2 + 100;
  const int top_px = (kHeightPx - side_px) / 2;
  auto found = detector.findMarkers(syntheticMarker(4, side_px, left_px, top_px));
  ASSERT_EQ(found.size(), 1u);
  ASSERT_TRUE(detector.estimatePose(found[0], pinholeCamera()));
  EXPECT_NEAR(found[0].tvec[0], 0.1, 0.005);
  EXPECT_NEAR(found[0].tvec[2], 0.5, 0.01);
}

TEST(Quaternion, ZeroRotationIsIdentity)
{
  const auto q = inspector_perception::rvecToQuaternion({0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(q[3], 1.0);
  EXPECT_DOUBLE_EQ(q[0], 0.0);
}

TEST(Quaternion, QuarterTurnAboutZ)
{
  const auto q = inspector_perception::rvecToQuaternion({0.0, 0.0, M_PI / 2.0});
  EXPECT_NEAR(q[2], std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(q[3], std::sqrt(0.5), 1e-12);
  EXPECT_NEAR(q[0], 0.0, 1e-12);
}
