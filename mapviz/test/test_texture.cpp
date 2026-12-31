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

#include <QOpenGLFunctions>

#include <cstdint>
#include <string>
#include <utility>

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
  texture.Upload(GL_RGB, 1, 1, pixel);
  EXPECT_TRUE(texture.NeedsUpload());
  EXPECT_FALSE(texture.Exists());
  texture.Bind();
}
