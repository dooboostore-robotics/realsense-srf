#include "realsense_srf/frame_encode.hpp"

#include <cstddef>
#include <cstdio>  // jpeglib.h needs size_t and FILE declared first

#include <jpeglib.h>

#include <algorithm>
#include <csetjmp>
#include <cstdlib>
#include <cstring>

namespace realsense_srf {

namespace {

struct JpegErrorManager {
  jpeg_error_mgr pub;
  std::jmp_buf jump;
};

void jpeg_error_exit(j_common_ptr info) { std::longjmp(reinterpret_cast<JpegErrorManager*>(info->err)->jump, 1); }

// One per thread: output buffer (written by jpeg_mem_dest). Reserving the source size once avoids a realloc per frame.
struct OutputBuffer {
  unsigned char* data = nullptr;
  unsigned long capacity = 0;
  ~OutputBuffer() { std::free(data); }
};

}  // namespace

std::vector<std::uint8_t> encode_jpeg_rgb(const std::uint8_t* bytes, int width, int height, int stride, int quality) {
  if (bytes == nullptr || width <= 0 || height <= 0 || stride < width * 3) return {};
  thread_local OutputBuffer buffer;
  // Assume JPEG never exceeds the source (RGB8). If it does, the library allocates a new buffer, which is safe (freed below).
  const unsigned long need = static_cast<unsigned long>(width) * static_cast<unsigned long>(height) * 3 + 4096;
  if (buffer.capacity < need) {
    std::free(buffer.data);
    buffer.data = static_cast<unsigned char*>(std::malloc(need));
    buffer.capacity = buffer.data != nullptr ? need : 0;
    if (buffer.data == nullptr) return {};
  }

  jpeg_compress_struct compressor{};
  JpegErrorManager error{};
  compressor.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  unsigned char* output = buffer.data;
  unsigned long output_size = buffer.capacity;
  bool created = false;
  if (setjmp(error.jump) != 0) {
    if (created) jpeg_destroy_compress(&compressor);
    if (output != buffer.data) std::free(output);
    return {};
  }
  jpeg_create_compress(&compressor);
  created = true;
  jpeg_mem_dest(&compressor, &output, &output_size);
  compressor.image_width = static_cast<JDIMENSION>(width);
  compressor.image_height = static_cast<JDIMENSION>(height);
  compressor.input_components = 3;
  compressor.in_color_space = JCS_RGB;
  jpeg_set_defaults(&compressor);
  jpeg_set_quality(&compressor, std::clamp(quality, 1, 100), TRUE);
  compressor.dct_method = JDCT_FASTEST;
  jpeg_start_compress(&compressor, TRUE);
  JSAMPROW rows[16];  // several rows at a time (4:2:0 MCU height is 16)
  while (compressor.next_scanline < compressor.image_height) {
    const int count = static_cast<int>(std::min<JDIMENSION>(16, compressor.image_height - compressor.next_scanline));
    for (int i = 0; i < count; ++i) {
      rows[i] = const_cast<JSAMPROW>(bytes + static_cast<std::size_t>(compressor.next_scanline + i) * static_cast<std::size_t>(stride));
    }
    jpeg_write_scanlines(&compressor, rows, static_cast<JDIMENSION>(count));
  }
  jpeg_finish_compress(&compressor);
  std::vector<std::uint8_t> result(output, output + output_size);
  jpeg_destroy_compress(&compressor);
  if (output != buffer.data) std::free(output);  // buffer the library allocated on overflow
  return result;
}

void decimate_rgb(const std::uint8_t* src, int width, int height, int stride, int factor, bool bgr, std::uint8_t* out) {
  const int ow = width / factor, oh = height / factor;
  for (int y = 0; y < oh; ++y) {
    const std::uint8_t* s = src + static_cast<std::size_t>(y * factor) * static_cast<std::size_t>(stride);
    std::uint8_t* d = out + static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) * 3;
    const std::size_t step = static_cast<std::size_t>(factor) * 3;
    if (bgr) {
      for (int x = 0; x < ow; ++x, s += step, d += 3) {
        d[0] = s[2];
        d[1] = s[1];
        d[2] = s[0];
      }
    } else if (factor == 1) {
      std::memcpy(d, s, static_cast<std::size_t>(ow) * 3);
    } else {
      for (int x = 0; x < ow; ++x, s += step, d += 3) std::memcpy(d, s, 3);
    }
  }
}

void decimate_z16(const std::uint8_t* src, int width, int height, int stride, int factor, std::uint8_t* out) {
  const int ow = width / factor, oh = height / factor;
  for (int y = 0; y < oh; ++y) {
    const std::uint8_t* s = src + static_cast<std::size_t>(y * factor) * static_cast<std::size_t>(stride);
    std::uint8_t* d = out + static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) * 2;
    if (factor == 1) {
      std::memcpy(d, s, static_cast<std::size_t>(ow) * 2);
    } else {
      const std::size_t step = static_cast<std::size_t>(factor) * 2;
      for (int x = 0; x < ow; ++x, s += step, d += 2) std::memcpy(d, s, 2);
    }
  }
}

}  // namespace realsense_srf
