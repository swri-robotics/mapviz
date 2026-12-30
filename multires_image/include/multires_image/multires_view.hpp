// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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

#ifndef MULTIRES_IMAGE__MULTIRES_VIEW_HPP_
#define MULTIRES_IMAGE__MULTIRES_VIEW_HPP_

// QT libraries
#include <QOpenGLFunctions_1_1>
#include <QOpenGLWidget>

#include <multires_image/tile_set.hpp>
#include <multires_image/tile_cache.hpp>

namespace mapviz_plugins
{
class MultiresView : protected QOpenGLFunctions_1_1
{
public:
  MultiresView(multires_image::TileSet * tiles, QOpenGLWidget * widget);
  ~MultiresView() = default;

  const multires_image::TileCache * Cache() {return &m_cache;}

  /// Centers the view on (@p x, @p y) at @p scale meters per device pixel.  It
  /// reaches @p half_width and @p half_height to each side, in the tile set's units.
  void SetView(double x, double y, double half_width, double half_height, double scale);

  void Draw();

  void Exit() {m_cache.Exit();}

  /// The layer that SetView() chose.
  int Layer() const {return m_currentLayer;}

private:
  multires_image::TileSet * m_tiles;
  multires_image::TileCache m_cache;
  int m_currentLayer;
  int m_startRow;
  int m_startColumn;
  int m_endRow;
  int m_endColumn;

  double min_scale_;
  bool gl_initialized_ = false;
};
}  // namespace mapviz_plugins

#endif  // MULTIRES_IMAGE__MULTIRES_VIEW_HPP_
