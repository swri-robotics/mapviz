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

#include <mapviz_plugins/image_overlay.hpp>

#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QRect>

#include <algorithm>
#include <cmath>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

namespace mapviz_plugins
{
void ImageOverlay::SetImage(const cv::Mat & image)
{
  CV_Assert(image.type() == CV_8UC3);
  image_ = image;
  changed_ = true;
}

QRect ImageOverlay::DevicePixels(
  double x, double y, const cv::Size2d & size, double pixel_ratio)
{
  return QRect(
    static_cast<int>(std::lround(x * pixel_ratio)), static_cast<int>(std::lround(y * pixel_ratio)),
    std::max(1, static_cast<int>(std::lround(size.width * pixel_ratio))),
    std::max(1, static_cast<int>(std::lround(size.height * pixel_ratio))));
}

void ImageOverlay::Upload()
{
  if (texture_ == 0) {
    glGenTextures(1, &texture_);
    context_ = QOpenGLContext::currentContext();
  }
  glBindTexture(GL_TEXTURE_2D, texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);

  cv::Mat image = image_;
  GLint max_side = 0;
  glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max_side);
  if (max_side > 0 && std::max(image.cols, image.rows) > max_side) {
    cv::resize(
      image, image, cv::Size(std::min(image.cols, max_side), std::min(image.rows, max_side)),
      0, 0, cv::INTER_AREA);
  }
  // OpenGL otherwise expects each row to start on a 4 byte boundary, which a BGR
  // row only does when its width is a multiple of 4.
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glPixelStorei(GL_UNPACK_ROW_LENGTH, static_cast<GLint>(image.step / image.elemSize()));
  glTexImage2D(
    GL_TEXTURE_2D, 0, GL_RGB8, image.cols, image.rows, 0, GL_BGR, GL_UNSIGNED_BYTE, image.ptr());
  glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  changed_ = false;
}

void ImageOverlay::Draw(const QOpenGLWidget & canvas, const QRect & place)
{
  if (image_.empty()) {
    return;
  }
  if (texture_ != 0 && context_ != QOpenGLContext::currentContext()) {
    // It went away with its context.
    texture_ = 0;
  }

  glPushAttrib(GL_ENABLE_BIT | GL_TEXTURE_BIT | GL_CURRENT_BIT | GL_TRANSFORM_BIT);
  if (texture_ == 0 || changed_) {
    Upload();
  }

  const double ratio = canvas.devicePixelRatioF();
  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  glOrtho(
    0.0, std::floor(canvas.width() * ratio), std::floor(canvas.height() * ratio), 0.0, -0.5, 0.5);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();

  glEnable(GL_TEXTURE_2D);
  glDisable(GL_BLEND);
  glDisable(GL_POLYGON_SMOOTH);
  glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
  glBindTexture(GL_TEXTURE_2D, texture_);
  const int right = place.x() + place.width();
  const int bottom = place.y() + place.height();
  glBegin(GL_QUADS);
  glTexCoord2d(0.0, 0.0);
  glVertex2i(place.x(), place.y());
  glTexCoord2d(1.0, 0.0);
  glVertex2i(right, place.y());
  glTexCoord2d(1.0, 1.0);
  glVertex2i(right, bottom);
  glTexCoord2d(0.0, 1.0);
  glVertex2i(place.x(), bottom);
  glEnd();

  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glPopAttrib();
}

void ImageOverlay::Release()
{
  if (texture_ != 0 && context_ && context_ == QOpenGLContext::currentContext()) {
    glDeleteTextures(1, &texture_);
  }
  texture_ = 0;
}
}  // namespace mapviz_plugins
