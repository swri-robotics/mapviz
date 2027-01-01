// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of the Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
#ifndef MAPVIZ_PLUGINS__IMAGE_SIZE_HPP_
#define MAPVIZ_PLUGINS__IMAGE_SIZE_HPP_

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <opencv2/core.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace mapviz_plugins
{
/// Checks that an image's data holds the rows its size and step describe,
/// and returns what is wrong with it, or an empty string if nothing is.
///
/// cv_bridge makes these checks too, but before 4.1.1 it multiplies the
/// 32-bit fields of the message without widening them, so the products wrap
/// around: an image whose data is far smaller than its rows passes, and
/// reading it runs off the end of the data.  This works in 64 bits.
///
/// An empty image is wrong too.  cv_bridge takes the address of its first byte,
/// which aborts when cv_bridge is built with the standard library's assertions,
/// as it is on Fedora.
///
/// An encoding whose pixel size isn't known passes, and is left to cv_bridge.
inline std::string CheckImageSize(const sensor_msgs::msg::Image & image)
{
  if (image.width == 0 || image.height == 0 || image.data.empty()) {
    return "The image is empty";
  }
  uint64_t pixel_bytes = 0;
  try {
    pixel_bytes =
      static_cast<uint64_t>(sensor_msgs::image_encodings::bitDepth(image.encoding) / 8) *
      static_cast<uint64_t>(sensor_msgs::image_encodings::numChannels(image.encoding));
  } catch (const std::runtime_error &) {
    return "";
  }
  const uint64_t row_bytes = pixel_bytes * image.width;
  if (image.step < row_bytes) {
    return "Image rows of " + std::to_string(image.width) + " pixels need a step of at least " +
           std::to_string(row_bytes) + " bytes, but the step is " +
           std::to_string(image.step);
  }
  const uint64_t data_bytes = static_cast<uint64_t>(image.step) * image.height;
  if (image.data.size() < data_bytes) {
    return "Image of " + std::to_string(image.height) + " rows of " +
           std::to_string(image.step) + " bytes needs " + std::to_string(data_bytes) +
           " bytes of data, but has " + std::to_string(image.data.size());
  }
  return "";
}

/// Limits the size to draw an image at, in pixels, to one it can be scaled to.
///
/// Each side is at least 1, as cv::resize() throws for a side that rounds to 0.
/// A size with a side over 10000 is shrunk to fit, keeping its shape: a tall,
/// narrow image that keeps its aspect ratio could otherwise need more memory
/// than there is.
inline cv::Size2d LimitDrawnSize(double width, double height)
{
  constexpr double max_side = 10000.0;
  // In this order, std::max() also takes 1 over NaN.
  width = std::max(1.0, width);
  height = std::max(1.0, height);
  const double scale = std::min(1.0, max_side / std::max(width, height));
  return {std::max(1.0, width * scale), std::max(1.0, height * scale)};
}
}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__IMAGE_SIZE_HPP_
