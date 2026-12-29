#pragma once
#include <string>

namespace realsense_srf::viz {

// What the camera tab reads of every App
struct CameraTopics {
  std::string color = "camera/color/image_raw";
  std::string depth = "camera/depth/image_rect_raw";
  std::string process = "camera/depth/image_rect_raw/process";  // of the DepthProcessorNode, aligned to the color
  std::string points = "camera/depth/color/points";
};

}  // namespace realsense_srf::viz
