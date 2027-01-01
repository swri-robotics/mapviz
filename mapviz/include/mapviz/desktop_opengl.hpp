// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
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

#ifndef MAPVIZ__DESKTOP_OPENGL_HPP_
#define MAPVIZ__DESKTOP_OPENGL_HPP_

#include <QSurfaceFormat>

namespace mapviz
{
/**
 * The format for widgets that draw with OpenGL's fixed functions, such as
 * glBegin(), which OpenGL ES doesn't have.
 */
inline QSurfaceFormat DesktopOpenGlFormat()
{
  QSurfaceFormat format;
  format.setRenderableType(QSurfaceFormat::OpenGL);
  format.setProfile(QSurfaceFormat::CompatibilityProfile);
  // Currently targets OpenGL 2.1
  format.setVersion(2, 1);
  return format;
}

/**
 * Has Qt draw windows with desktop OpenGL too, unless the application chose
 * something else.  Call it in the constructor of any QOpenGLWidget that uses
 * DesktopOpenGlFormat().
 *
 * Qt combines the widget with the rest of its window using the window's own
 * context, which must share textures with the widget's.  On Wayland that context
 * is OpenGL ES by default, which can't share with desktop OpenGL.  Qt doesn't
 * report that, and draws some other texture, such as a flipped copy of the
 * window, in place of the widget.
 *
 * Calling this from the widget, rather than from main(), covers rqt too.  A
 * window only gets its context once it has a QOpenGLWidget, so this is early
 * enough unless another plugin has already added one to the same window.
 */
inline void UseDesktopOpenGlForWindows()
{
  QSurfaceFormat format = QSurfaceFormat::defaultFormat();
  if (format.renderableType() == QSurfaceFormat::DefaultRenderableType) {
    format.setRenderableType(QSurfaceFormat::OpenGL);
    QSurfaceFormat::setDefaultFormat(format);
  }
}
}  // namespace mapviz

#endif  // MAPVIZ__DESKTOP_OPENGL_HPP_
