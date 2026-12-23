// Depth processing (depth_processing.hpp): gap filling, floor fit, the whole pipeline
#include <algorithm>
#include <cmath>

#include "realsense_srf/depth_processing.hpp"
#include "realsense_srf/frame_encode.hpp"
#include "srf_engine/math.hpp"
#include "test_framework.hpp"

using namespace realsense_srf;

SRF_TEST(depth_fill_joins_fragments_but_not_object_to_floor) {
  // One row: two empty cells inside an object (500 mm), one between the object and the floor (1000 mm)
  std::vector<std::uint16_t> row{500, 500, 0, 0, 510, 0, 1000, 1000, 1000, 1000};
  CHECK_EQ(std::size_t{2}, fill_depth_gaps(row, 10, 1, 4, 30.0));
  CHECK(row[2] > 500 && row[2] < 510);  // interpolated between the ends
  CHECK(row[3] > 500 && row[3] < 510);
  CHECK_EQ(std::uint16_t{0}, row[5]);   // 510 vs 1000: a different surface, left empty
  std::vector<std::uint16_t> wide{500, 0, 0, 0, 0, 0, 500};
  CHECK_EQ(std::size_t{0}, fill_depth_gaps(wide, 7, 1, 4, 30.0));  // 5 cells > max_gap 4
  std::vector<std::uint16_t> column{700, 0, 0, 705};               // columns too
  CHECK_EQ(std::size_t{2}, fill_depth_gaps(column, 1, 4, 4, 30.0));
}

namespace {
// Camera 0.49 m above the base origin looking straight down (optical z = -base z), rolled 4° in reality
struct TiltedFloor {
  CameraIntrinsics k{100, 80, 60.0, 60.0, 50.0, 40.0};
  srf_engine::msgs::Transform model, truth;
  std::vector<std::uint16_t> mm;
  TiltedFloor() {
    model.translation = {0.0, 0.0, 0.49};
    model.rotation = {1.0, 0.0, 0.0, 0.0};
    truth = model;
    truth.rotation = srf_engine::math::multiply(srf_engine::math::from_axis_angle({1, 0, 0}, 4.0 * M_PI / 180.0), model.rotation);
    mm.resize(100 * 80);
    for (int y = 0; y < 80; ++y)
      for (int x = 0; x < 100; ++x) {
        const auto dir = srf_engine::math::rotate(truth.rotation, srf_engine::msgs::Vector3{(x - 50.0) / 60.0, (y - 40.0) / 60.0, 1.0});
        mm[static_cast<std::size_t>(y * 100 + x)] = static_cast<std::uint16_t>(std::lround((-0.01 - 0.49) / dir.z * 1000.0));
      }
  }
  // Highest |z - floor| over the image with a given camera pose
  double worst(const srf_engine::msgs::Transform& pose) const {
    double w = 0.0;
    for (int y = 0; y < 80; y += 7)
      for (int x = 0; x < 100; x += 7) {
        const double z = mm[static_cast<std::size_t>(y * 100 + x)] / 1000.0;
        const auto p = srf_engine::math::apply(pose, srf_engine::msgs::Vector3{(x - 50.0) * z / 60.0, (y - 40.0) * z / 60.0, z});
        w = std::max(w, std::abs(p.z + 0.01));
      }
    return w;
  }
};
}  // namespace

SRF_TEST(fit_floor_corrects_a_tilted_camera) {
  const TiltedFloor s;
  CHECK(s.worst(s.model) > 0.02);  // with the model pose the floor rises 2-3 cm at one side
  const auto fixed = fit_floor(s.mm, s.k, s.model, -0.01);
  CHECK(fixed.has_value());
  CHECK(fixed && s.worst(*fixed) < 0.004);
  CHECK(!fit_floor(std::vector<std::uint16_t>(100 * 80, 0), s.k, s.model, -0.01).has_value());  // no floor points
}

SRF_TEST(process_depth_runs_every_step) {
  const TiltedFloor s;
  DepthInput in;
  in.depth_mm = s.mm;
  in.depth = in.color = s.k;
  in.base_from_depth = in.base_from_color = s.model;
  // Mask the left quarter, punch a 2-pixel hole in the middle
  in.depth_mm[40 * 100 + 60] = in.depth_mm[40 * 100 + 61] = 0;
  DepthProcessingOptions o;
  o.mask = {{{0, 0}, {250, 0}, {250, 1000}, {0, 1000}}};
  o.floor_fit = true;
  o.fill = {true, 4, 30.0};
  const auto out = process_depth(in, o);
  CHECK(out.has_value());
  if (!out) return;
  CHECK(out->fitted);
  CHECK(std::abs(out->angle_deg - 4.0) < 0.5);
  CHECK_EQ(100, out->width);
  CHECK_EQ(std::uint16_t{0}, out->mm[40 * 100 + 10]);  // masked
  CHECK(out->mm[40 * 100 + 60] != 0);                  // filled
  CHECK(out->filled >= 2);
  // Range limit and body box drop everything here (the floor is ~0.5 m away and under the box)
  o.max_range_m = 0.3;
  CHECK(process_depth(in, o)->filled == 0);
  o.max_range_m = 3.0;
  o.floor_fit = false;
  o.body = {-1.0, 1.0, 1.0};
  const auto body = process_depth(in, o);
  CHECK(body && std::all_of(body->mm.begin(), body->mm.end(), [](std::uint16_t v) { return v == 0; }));
  CHECK(!process_depth(DepthInput{}, o).has_value());  // unusable input
}

SRF_TEST(mask_image_fills_rows_as_the_per_pixel_test_does) {
  // star (concave, edges crossing rows many times), a triangle past the image edge, a degenerate polygon
  const std::vector<Polygon> mask = {{{100, 100}, {500, 300}, {900, 80}, {700, 500}, {950, 900}, {500, 650}, {120, 950}, {300, 500}},
                                     {{-200, 400}, {150, 420}, {-50, 990}},
                                     {{10, 10}, {20, 20}}};
  const int w = 97, h = 53;
  const auto got = mask_image(w, h, mask);
  std::size_t wrong = 0, set = 0;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const double u = (x + 0.5) / w * 1000.0, v = (y + 0.5) / h * 1000.0;
      bool any = false;
      for (const auto& poly : mask) {
        if (poly.size() < 3) continue;
        bool in = false;
        for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
          if ((poly[i][1] > v) != (poly[j][1] > v) && u < (poly[j][0] - poly[i][0]) * (v - poly[i][1]) / (poly[j][1] - poly[i][1]) + poly[i][0]) in = !in;
        any = any || in;
      }
      wrong += (got[static_cast<std::size_t>(y * w + x)] != 0) != any;
      set += any;
    }
  CHECK(wrong == 0);
  CHECK(set > 500 && set < static_cast<std::size_t>(w * h));
}

SRF_TEST(depth_decimation_takes_the_median_and_never_mixes_two_surfaces) {
  // Five 2x2 cells side by side: empty, two readings, a wrong match, half on each of two surfaces, one pixel left
  const std::vector<std::uint16_t> depth{0, 0, 1000, 0, 1000, 5000, 3000, 1000, 0, 0,   //
                                         0, 0, 0, 1010, 1004, 1002, 1002, 3010, 700, 0};
  std::vector<std::uint16_t> out(5);
  decimate_z16(reinterpret_cast<const std::uint8_t*>(depth.data()), 10, 2, 20, 2, reinterpret_cast<std::uint8_t*>(out.data()));
  CHECK((out == std::vector<std::uint16_t>{0, 1005, 1003, 1002, 700}));
}

SRF_TEST(decimated_depth_lies_where_scaled_puts_the_lens) {
  // A wall at 45 degrees to the camera: x + z = 3 m. Every decimated pixel must land on it
  const CameraIntrinsics lens{848, 480, 425.0, 425.0, 422.0, 238.0};
  std::vector<std::uint16_t> depth(848U * 480U), out(424U * 240U);
  for (int y = 0; y < 480; ++y)
    for (int x = 0; x < 848; ++x) depth[static_cast<std::size_t>(y * 848 + x)] = static_cast<std::uint16_t>(std::lround(3000.0 / (1.0 + (x - lens.cx) / lens.fx)));
  decimate_z16(reinterpret_cast<const std::uint8_t*>(depth.data()), 848, 480, 848 * 2, 2, reinterpret_cast<std::uint8_t*>(out.data()));
  const auto half = scaled(lens, 424, 240);
  double off = 0.0, corner = 0.0, recorded = 0.0;
  int count = 0;
  for (int x = 100; x < 424; ++x, ++count) {
    const double ray = (x - half.cx) / half.fx, z = out[static_cast<std::size_t>(120 * 424 + x)], z0 = depth[static_cast<std::size_t>(240 * 848 + 2 * x)];
    off += ray * z + z - 3000.0, corner += ray * z0 + z0 - 3000.0, recorded += (x - lens.cx / 2.0) / half.fx * z0 + z0 - 3000.0;
  }
  CHECK(std::abs(off / count) < 0.3);     // mm
  CHECK(std::abs(corner / count) > 1.0);  // the top-left pixel alone, as before, is off the wall
  CHECK(std::abs(recorded / count) < 0.3);  // unless its lens centre is cx / 2: how old recordings are read
}
