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

#include <mapviz/texture.hpp>

#include <QImage>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <Qt>
#include <QtGlobal>
#include <qopenglext.h>

#include <algorithm>
#include <utility>

namespace mapviz
{
namespace
{
GLint InternalFormat(GLenum format)
{
  switch (format) {
    case GL_RGBA:
    case GL_BGRA:
      return GL_RGBA8;
    case GL_RGB:
    case GL_BGR:
      return GL_RGB8;
    default:
      return GL_LUMINANCE8;
  }
}
}  // namespace

Texture::Texture(Scaling scaling, Edges edges)
: scaling_(scaling),
  edges_(edges)
{
}

Texture::Texture(Texture && other) noexcept
: id_(std::exchange(other.id_, 0)),
  current_(std::exchange(other.current_, false)),
  scaling_(other.scaling_),
  edges_(other.edges_)
{
}

Texture & Texture::operator=(Texture && other) noexcept
{
  if (this != &other) {
    id_ = std::exchange(other.id_, 0);
    current_ = std::exchange(other.current_, false);
    scaling_ = other.scaling_;
    edges_ = other.edges_;
  }
  return *this;
}

QImage Texture::ScaledDown(
  GLenum format, int width, int height, const void * pixels, int row_length, int max_side)
{
  // The order of the color channels makes no difference to scaling.
  QImage::Format image_format = QImage::Format_Grayscale8;
  int channels = 1;
  if (format == GL_RGBA || format == GL_BGRA) {
    image_format = QImage::Format_RGBA8888;
    channels = 4;
  } else if (format == GL_RGB || format == GL_BGR) {
    image_format = QImage::Format_RGB888;
    channels = 3;
  }
  const QImage image(
    static_cast<const uchar *>(pixels), width, height,
    channels * (row_length > 0 ? row_length : width), image_format);
  // Scaling can change the format.
  return image.scaled(
    std::min(width, max_side), std::min(height, max_side),
    Qt::IgnoreAspectRatio, Qt::SmoothTransformation).convertToFormat(image_format);
}

bool Texture::Upload(
  GLenum format, int width, int height, const void * pixels, int row_length)
{
  QOpenGLContext * context = QOpenGLContext::currentContext();
  if (context == nullptr) {
    return false;
  }
  QOpenGLFunctions * gl = context->functions();

  // OpenGL makes no texture at all from an image that is too large.
  GLint max_side = 0;
  gl->glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_side);
  const bool too_large = max_side > 0 && std::max(width, height) > max_side;
  QImage scaled;
  // OpenGL expects each row to start on a 4 byte boundary unless told otherwise,
  // which a row of 1 or 3 byte pixels only does when its width is a multiple of
  // 4.  QImage's rows always do.
  GLint alignment = 1;
  if (too_large) {
    scaled = ScaledDown(format, width, height, pixels, row_length, max_side);
    width = scaled.width();
    height = scaled.height();
    pixels = scaled.constBits();
    row_length = 0;
    alignment = 4;
  }

  if (id_ == 0) {
    gl->glGenTextures(1, &id_);
  }
  gl->glBindTexture(GL_TEXTURE_2D, id_);

  const GLint edges = edges_ == Edges::Repeat ? GL_REPEAT : GL_CLAMP_TO_EDGE;
  gl->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, edges);
  gl->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, edges);
  const GLint enlarging = scaling_ == Scaling::Sharp ? GL_NEAREST : GL_LINEAR;
  const bool mipmapped = scaling_ == Scaling::Mipmapped;
  gl->glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, enlarging);
  gl->glTexParameteri(
    GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mipmapped ? GL_LINEAR_MIPMAP_LINEAR : enlarging);
  if (mipmapped) {
    gl->glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
  }

  gl->glPixelStorei(GL_UNPACK_ALIGNMENT, alignment);
  gl->glPixelStorei(GL_UNPACK_ROW_LENGTH, row_length);
  gl->glTexImage2D(
    GL_TEXTURE_2D, 0, InternalFormat(format), width, height, 0, format, GL_UNSIGNED_BYTE, pixels);
  gl->glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  gl->glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  gl->glBindTexture(GL_TEXTURE_2D, 0);
  current_ = true;
  return too_large;
}

void Texture::Bind() const
{
  if (QOpenGLContext * context = QOpenGLContext::currentContext()) {
    context->functions()->glBindTexture(GL_TEXTURE_2D, id_);
  }
}

void Texture::Release()
{
  QOpenGLContext * context = QOpenGLContext::currentContext();
  if (id_ != 0 && context != nullptr) {
    context->functions()->glDeleteTextures(1, &id_);
  }
  id_ = 0;
  current_ = false;
}
}  // namespace mapviz
