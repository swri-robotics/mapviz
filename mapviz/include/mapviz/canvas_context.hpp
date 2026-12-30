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

#ifndef MAPVIZ__CANVAS_CONTEXT_HPP_
#define MAPVIZ__CANVAS_CONTEXT_HPP_

#include <QOpenGLContext>
#include <QOpenGLWidget>

namespace mapviz
{
/**
 * Makes a canvas's OpenGL context current for as long as this exists.
 *
 * Displays need it to make or free textures outside of Draw(), such as in
 * Shutdown() or in a slot, where the context isn't necessarily current.  Qt
 * can't free a texture without it, and leaves the texture in GPU memory.
 */
class CanvasContext
{
public:
  /// @p canvas may be null, or have no context yet; see Current().
  explicit CanvasContext(QOpenGLWidget * canvas)
  {
    if (canvas == nullptr || canvas->context() == nullptr || !canvas->context()->isValid()) {
      return;
    }
    if (QOpenGLContext::currentContext() != canvas->context()) {
      canvas->makeCurrent();
      made_current_ = canvas;
    }
    current_ = QOpenGLContext::currentContext() == canvas->context();
  }

  ~CanvasContext()
  {
    if (made_current_ != nullptr) {
      made_current_->doneCurrent();
    }
  }

  CanvasContext(const CanvasContext &) = delete;
  CanvasContext & operator=(const CanvasContext &) = delete;

  /// Whether the canvas's context is current.  At startup or while shutting
  /// down there may be none.
  bool Current() const {return current_;}

private:
  QOpenGLWidget * made_current_ = nullptr;
  bool current_ = false;
};
}  // namespace mapviz

#endif  // MAPVIZ__CANVAS_CONTEXT_HPP_
