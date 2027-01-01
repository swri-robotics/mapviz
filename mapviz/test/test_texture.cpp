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
// *****************************************************************************

#include <gtest/gtest.h>

#include <QColor>
#include <QImage>
#include <QOpenGLFunctions>
#include <QSize>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/texture.hpp>

namespace
{
/// A texture that has the latest image, without needing OpenGL to make one.
class UploadedTexture : public mapviz::Texture
{
public:
  explicit UploadedTexture(GLuint id)
  : Texture(Scaling::Smooth)
  {
    id_ = id;
    current_ = true;
  }

  using Texture::ScaledDown;
};

mapviz::Texture Empty() {return mapviz::Texture(mapviz::Texture::Scaling::Smooth);}
}  // namespace

TEST(Texture, NeedsAnUploadAtFirstAndWhenTheImageChanges)
{
  EXPECT_TRUE(Empty().NeedsUpload());
  EXPECT_FALSE(Empty().Exists());

  UploadedTexture texture(7);
  EXPECT_FALSE(texture.NeedsUpload());
  texture.Invalidate();
  EXPECT_TRUE(texture.NeedsUpload());
  EXPECT_TRUE(texture.Exists());
}

TEST(Texture, NeedsAnUploadAfterItsRelease)
{
  UploadedTexture texture(7);
  texture.Release();
  EXPECT_TRUE(texture.NeedsUpload());
  EXPECT_FALSE(texture.Exists());
}

TEST(Texture, MovesTheTexture)
{
  UploadedTexture texture(7);
  mapviz::Texture moved(std::move(texture));
  EXPECT_FALSE(moved.NeedsUpload());
  EXPECT_FALSE(texture.Exists());

  mapviz::Texture assigned = Empty();
  assigned = std::move(moved);
  EXPECT_FALSE(assigned.NeedsUpload());
  EXPECT_FALSE(moved.Exists());
}

TEST(Texture, StaysEmptyWithoutAContext)
{
  mapviz::Texture texture = Empty();
  const uint8_t pixel[3] = {1, 2, 3};
  EXPECT_FALSE(texture.Upload(GL_RGB, 1, 1, pixel));
  EXPECT_TRUE(texture.NeedsUpload());
  EXPECT_FALSE(texture.Exists());
  texture.Bind();
}

TEST(Texture, ScalesDownAnImageTooLargeForTheGpu)
{
  // OpenGL made no texture from it, so it was drawn in white (#1265, #1349).
  // This one is 64 by 8 pixels, with 3 more between its rows that aren't part
  // of it.  The left half is (10, 200, 30) and the right half (70, 80, 90).
  for (const GLenum format : {GL_RGB, GL_RGBA, GL_LUMINANCE}) {
    SCOPED_TRACE(format);
    const size_t channels = format == GL_RGB ? 3 : format == GL_RGBA ? 4 : 1;
    const uint8_t left[] = {10, 200, 30, 255};
    const uint8_t right[] = {70, 80, 90, 255};
    std::vector<uint8_t> pixels(67 * 8 * channels, 123);
    for (size_t y = 0; y < 8; y++) {
      for (size_t x = 0; x < 64; x++) {
        for (size_t c = 0; c < channels; c++) {
          pixels[(y * 67 + x) * channels + c] = x < 32 ? left[c] : right[c];
        }
      }
    }

    // Each side only shrinks if it has to.
    const QImage image = UploadedTexture::ScaledDown(format, 64, 8, pixels.data(), 67, 16);
    ASSERT_EQ(QSize(16, 8), image.size());
    EXPECT_EQ(static_cast<int>(channels) * 8, image.depth());
    EXPECT_EQ(0, image.bytesPerLine() % 4);
    for (size_t c = 0; c < channels; c++) {
      EXPECT_EQ(left[c], image.constScanLine(7)[2 * channels + c]);
      EXPECT_EQ(right[c], image.constScanLine(7)[15 * channels + c]);
    }
    EXPECT_EQ(
      QSize(5, 5), UploadedTexture::ScaledDown(format, 64, 8, pixels.data(), 67, 5).size());
  }
}

TEST(Texture, KeepsColorsNextToTransparentPixelsWhenScalingDown)
{
  // Transparent pixels are often black, which mustn't darken the ones next to
  // them.
  const std::vector<uint8_t> pixels = {0, 0, 0, 0, 200, 100, 50, 255};
  const QImage image = UploadedTexture::ScaledDown(GL_RGBA, 2, 1, pixels.data(), 0, 1);
  const QColor color = image.pixelColor(0, 0);
  EXPECT_NEAR(200, color.red(), 2);
  EXPECT_NEAR(100, color.green(), 2);
  EXPECT_NEAR(50, color.blue(), 2);
  EXPECT_NEAR(128, color.alpha(), 2);
}
