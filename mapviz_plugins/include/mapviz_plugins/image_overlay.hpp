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

#ifndef MAPVIZ_PLUGINS__IMAGE_OVERLAY_HPP_
#define MAPVIZ_PLUGINS__IMAGE_OVERLAY_HPP_

#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPointer>
#include <QRect>

#include <opencv2/core.hpp>

namespace mapviz_plugins
{
/**
 * An image drawn over the map, at a fixed place on the canvas.
 *
 * It is kept in a texture, which is only filled again when the image changes.
 * Any part of it can be outside the canvas.
 */
class ImageOverlay
{
public:
  /// Shows @p image, of type CV_8UC3 in BGR order, from the next Draw() on.  It
  /// isn't copied, so call this again after changing its pixels.
  void SetImage(const cv::Mat & image);

  /// Where an overlay is on the canvas in device pixels, given in logical ones
  /// from the top left corner.
  static QRect DevicePixels(double x, double y, const cv::Size2d & size, double pixel_ratio);

  /// Draws the image at @p place, in device pixels.  Needs the GL context of
  /// @p canvas.
  void Draw(const QOpenGLWidget & canvas, const QRect & place);

  /// Frees the texture, which is made again if this is drawn again.  Needs the GL
  /// context it was drawn with.
  void Release();

private:
  /// Fills the texture with the image.
  void Upload();

  cv::Mat image_;
  bool changed_ = false;
  GLuint texture_ = 0;
  /// The context the texture is in.  A canvas gets another one when it is moved to
  /// another window.
  QPointer<QOpenGLContext> context_;
};
}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__IMAGE_OVERLAY_HPP_
