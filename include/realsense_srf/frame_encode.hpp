#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace realsense_srf {

// RealSense frame processing (pure functions independent of librealsense — called per frame on the worker thread).

// RGB8 (row stride in bytes) → JPEG. Reuses a per-thread output buffer and uses the fast DCT (JDCT_FASTEST).
[[nodiscard]] std::vector<std::uint8_t> encode_jpeg_rgb(const std::uint8_t* rgb, int width, int height, int stride, int quality);

// JPEG → RGB8 (stride width * 3). Empty on a broken JPEG; width/height are set on success.
[[nodiscard]] std::vector<std::uint8_t> decode_jpeg_rgb(const std::uint8_t* jpeg, std::size_t size, int& width, int& height);

// Picks one pixel every factor cells (nearest). out fills (width/factor) x (height/factor) fully. bgr swaps R and B.
void decimate_rgb(const std::uint8_t* src, int width, int height, int stride, int factor, bool bgr, std::uint8_t* out);
// Z16 (16-bit little-endian): the median of the measured (non-zero) depths in each factor x factor cell. It sits at the centre of the cell, where scaled() puts the lens.
void decimate_z16(const std::uint8_t* src, int width, int height, int stride, int factor, std::uint8_t* out);

}  // namespace realsense_srf
