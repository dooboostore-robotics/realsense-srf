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
  if (setjmp(error.jump) != 0) {
    // 늘 놓는다: setjmp 뒤에 바꾼 지역 변수 (created 플래그) 는 longjmp 로 돌아오면 값이 보장되지 않아 해제가 건너뛰어졌다.
    // 0 으로 채운 구조체에는 destroy 가 아무 일도 안 한다 (mem == NULL)
    jpeg_destroy_compress(&compressor);
    if (output != buffer.data) std::free(output);
    return {};
  }
  jpeg_create_compress(&compressor);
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

std::vector<std::uint8_t> decode_jpeg_rgb(const std::uint8_t* jpeg, std::size_t size, int& width, int& height) {
  if (jpeg == nullptr || size == 0) return {};
  jpeg_decompress_struct decompressor{};
  JpegErrorManager error{};
  decompressor.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  std::vector<std::uint8_t> rgb;
  if (setjmp(error.jump) != 0) {
    jpeg_destroy_decompress(&decompressor);  // 늘 놓는다 (위 encode 와 같은 까닭): 깨진 JPEG 마다 새고 있었다
    return {};
  }
  jpeg_create_decompress(&decompressor);
  jpeg_mem_src(&decompressor, jpeg, static_cast<unsigned long>(size));
  jpeg_read_header(&decompressor, TRUE);
  decompressor.out_color_space = JCS_RGB;
  decompressor.dct_method = JDCT_FASTEST;
  jpeg_start_decompress(&decompressor);
  const int w = static_cast<int>(decompressor.output_width), h = static_cast<int>(decompressor.output_height);
  rgb.resize(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3);
  while (decompressor.output_scanline < decompressor.output_height) {
    JSAMPROW row = rgb.data() + static_cast<std::size_t>(decompressor.output_scanline) * static_cast<std::size_t>(w) * 3;
    jpeg_read_scanlines(&decompressor, &row, 1);
  }
  jpeg_finish_decompress(&decompressor);
  jpeg_destroy_decompress(&decompressor);
  width = w, height = h;
  return rgb;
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
  if (factor == 1) {
    for (int y = 0; y < oh; ++y) std::memcpy(out + static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) * 2, src + static_cast<std::size_t>(y) * static_cast<std::size_t>(stride), static_cast<std::size_t>(ow) * 2);
    return;
  }
  std::vector<std::uint16_t> seen(static_cast<std::size_t>(factor) * static_cast<std::size_t>(factor));
  for (int y = 0; y < oh; ++y)
    for (int x = 0; x < ow; ++x, out += 2) {
      std::size_t count = 0;
      for (int v = 0; v < factor; ++v) {
        const std::uint8_t* s = src + static_cast<std::size_t>(y * factor + v) * static_cast<std::size_t>(stride) + static_cast<std::size_t>(x * factor) * 2;
        for (int u = 0; u < factor; ++u, s += 2)
          if (const auto z = static_cast<std::uint16_t>(s[0] | (s[1] << 8)); z != 0) seen[count++] = z;
      }
      unsigned depth = 0;
      if (count > 0) {
        std::sort(seen.begin(), seen.begin() + static_cast<std::ptrdiff_t>(count));
        const unsigned low = seen[(count - 1) / 2], high = seen[count / 2];
        depth = high - low <= low / 32 ? (low + high + 1) / 2 : low;  // two surfaces in the cell: the nearer one, never a depth between them
      }
      out[0] = static_cast<std::uint8_t>(depth & 0xFFU), out[1] = static_cast<std::uint8_t>(depth >> 8U);
    }
}

}  // namespace realsense_srf
