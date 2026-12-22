#pragma once
// Colored point cloud from one depth frame (what librealsense's rs2::pointcloud + map_to(color) and ROS realsense2_camera's
// pointcloud.enable produce): every depth pixel becomes a 3D point in the depth optical frame, colored by the color pixel
// it projects to. Points that fall outside the color image are dropped, or kept with rgb 0 with allow_no_texture_points (as in ROS).
// Points the color lens can't see (hidden behind something nearer, e.g. the floor right behind a bottle) are dropped
// too, as librealsense's occlusion removal does — otherwise they get painted with the near object's color.
// color_mask: what the color lens sees of the robot itself (e.g. its gripper, closer than the depth camera's minimum
// range so it has no depth points to occlude with). Points landing there are hidden behind it and dropped as well.
// Pure function: no node, no threads. RealSenseNode runs it on its live images.
#include <cstdint>
#include <vector>

#include "realsense_srf/align_depth.hpp"
#include "realsense_srf/depth_processing.hpp"
#include "srf_engine/msgs.hpp"

namespace realsense_srf {

// depth_mm: depth.width x depth.height (0 = no depth). rgb: color.width x color.height RGB8, stride color.width * 3.
// Result: unorganized (height 1), is_dense, fields x y z rgb (FLOAT32; rgb holds 0x00RRGGBB bits), point_step 16.
// header is left empty for the caller (stamp, frame_id = the depth optical frame).
srf_engine::msgs::PointCloud2 make_point_cloud(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                               const std::vector<std::uint8_t>& rgb, const CameraIntrinsics& color,
                                               const CameraExtrinsics& color_from_depth, const std::vector<Polygon>& color_mask = {},
                                               double mask_shadow = 0.0, bool allow_no_texture_points = false);
// mask_shadow: the mask also hides this fraction of the color width to the left of each masked run — the stereo shadow of a
//   near occluder (the D435 matches from the left IR camera: the band left of a gripper finger is seen by one camera only and
//   sometimes gets a wrong, too-near depth instead of 0; width ≈ baseline · fx · (1/z_near − 1/z_far), ~10 % at 0.2 m vs 1 m)

}  // namespace realsense_srf
