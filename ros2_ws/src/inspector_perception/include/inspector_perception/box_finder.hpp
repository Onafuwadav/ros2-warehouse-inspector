// Finds coloured boxes standing on a flat surface in a colour + depth image, without ROS

#ifndef INSPECTOR_PERCEPTION__BOX_FINDER_HPP_
#define INSPECTOR_PERCEPTION__BOX_FINDER_HPP_

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/affine.hpp>

namespace inspector_perception
{

struct BoxColour
{
  std::string name;
  // Position on the colour wheel (deg, 0 to 360), which stays the same in light and shade
  double hue_deg = 0.0;
};

// Red, green and blue (0 to 1) -> hue (deg, 0 to 360)
// Throws std::invalid_argument for a value outside 0 to 1, or a grey, which has no hue
double hueOf(double red, double green, double blue);

struct BoxFinderParams
{
  std::vector<BoxColour> colours;
  double hue_tolerance_deg = 15.0;
  // Greyer (0 to 1) or darker (0 to 1) pixels than these have no reliable hue
  double min_saturation = 0.45;
  double min_value = 0.2;

  // Box width, depth and height (m)
  std::array<double, 3> size_m{0.04, 0.04, 0.07};
  // Height of the surface the boxes stand on (m, in the output frame)
  double surface_z_m = 0.4;
  // How far a point may be from the expected height of a box top (m)
  double top_tolerance_m = 0.01;
  // Anything nearer than this along x is the robot or the box it carries (m)
  double min_x_m = 0.0;
  // Smaller patches are too coarse to give a centre
  int min_top_px = 40;
};

struct FoundBox
{
  std::string colour;
  // Box centre in the output frame (m)
  cv::Vec3d centre;
};

class BoxFinder
{
public:
  // Throws std::invalid_argument if there are no colours, two share a hue range or a limit is wrong
  explicit BoxFinder(const BoxFinderParams & params);

  // 8-bit BGR image, float depth (m) of its size, intrinsics (px), optical frame's pose -> boxes
  // Throws std::invalid_argument if the images do not fit together or the intrinsics are unusable
  std::vector<FoundBox> find(
    const cv::Mat & bgr, const cv::Mat & depth_m, const cv::Matx33d & camera_matrix,
    const cv::Affine3d & camera_pose) const;

private:
  BoxFinderParams params_;
};

}  // namespace inspector_perception

#endif  // INSPECTOR_PERCEPTION__BOX_FINDER_HPP_
