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

#include <multires_image/QGLMap.hpp>

#include <QOpenGLFunctions>
#include <QPoint>
#include <QPointF>
#include <QWheelEvent>

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <string>

#include <mapviz/desktop_opengl.hpp>
#include <mapviz/qt_mouse_event_compat.hpp>
#include <multires_image/tile.hpp>
#include <multires_image/tile_cache.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_view.hpp>
#include "swri_transform_util/frames.h"
#include "swri_transform_util/georeference.h"

namespace multires_image
{
QGLMap::QGLMap(QWidget * parent)
: QOpenGLWidget(parent)
  , ui()
  , m_initialized(false)
  , m_scale(1.0)
  , m_x_per_y(1.0)
  , m_fit_scene(true)
  , m_mouseDown(false)
  , m_mouseDownX(0)
  , m_mouseDownY(0)
  , m_view_top_left(0, 0, 0)
  , m_view_bottom_right(0, 0, 0)
  , m_view_center(0, 0, 0)
  , m_scene_top_left(0, 0, 0)
  , m_scene_bottom_right(0, 0, 0)
  , m_scene_center(0, 0, 0)
{
  ui.setupUi(this);
  // With OpenGL ES, the default on Wayland, no tiles are drawn.
  mapviz::UseDesktopOpenGlForWindows();
  setFormat(mapviz::DesktopOpenGlFormat());
}

QGLMap::~QGLMap()
{
  RemoveTiles();
}

void QGLMap::Exit()
{
  if (m_tileView != nullptr) {
    m_tileView->Exit();
  }
}

void QGLMap::UpdateView()
{
  if (m_initialized) {
    if (m_fit_scene && m_tileView != nullptr) {
      m_scale = ScaleToFit(
        width(), height(),
        (m_scene_bottom_right.x() - m_scene_top_left.x()) / m_x_per_y,
        m_scene_top_left.y() - m_scene_bottom_right.y());
    }
    Recenter();

    if (m_tileView != nullptr) {
      UpdateTiles();
    }

    // paintGL() applies the view.  Mouse events get here without the OpenGL
    // context being current, so this can't.
    update();

    // Signal a view change as occured.  The minimap listens for this
    // so that it can update its view box.
    emit SignalViewChange(m_view_top_left.x(), m_view_top_left.y(),
      m_view_bottom_right.x(), m_view_bottom_right.y());
  }
}

void QGLMap::RemoveTiles()
{
  // This stops the threads that load the tiles.
  m_tileView.reset();
}

void QGLMap::SetTiles(TileSet * tiles)
{
  RemoveTiles();

  // The image can be rotated or flipped, so any corner can be the outermost.
  const swri_transform_util::GeoReference & geo = tiles->GeoReference();
  double left, top;
  geo.GetCoordinate(0, 0, left, top);
  double right = left;
  double bottom = top;
  for (const int column : {0, static_cast<int>(geo.Width())}) {
    for (const int row : {0, static_cast<int>(geo.Height())}) {
      double x, y;
      geo.GetCoordinate(column, row, x, y);
      left = std::min(left, x);
      right = std::max(right, x);
      top = std::max(top, y);
      bottom = std::min(bottom, y);
    }
  }

  m_scene_top_left = tf2::Vector3(left, top, 0);
  m_scene_bottom_right = tf2::Vector3(right, bottom, 0);
  m_scene_center = (m_scene_top_left + m_scene_bottom_right) / 2.0;
  m_x_per_y = XUnitsPerYUnit(tiles->Frame(), m_scene_center.y());

  m_view_center = m_scene_center;

  m_tileView = std::make_unique<TileView>(tiles, this);

  connect(
    m_tileView->Cache(), SIGNAL(SignalMemorySize(qint64)),
    SLOT(SetTextureMemory(qint64)));

  // Create connections for the texture loading functions which must
  // be executed on this object's thread.

  m_fit_scene = true;
  UpdateTiles();
}

void QGLMap::UpdateTiles()
{
  m_tileView->SetView(
    m_view_center.x(), m_view_center.y(),
    width() * m_scale * m_x_per_y * 0.5, height() * m_scale * 0.5, DeviceScale());
}

double QGLMap::DeviceScale() const
{
  // m_scale is per logical pixel, but the tile layer has to match the device
  // pixels a scaled (HiDPI) display draws with.
  return m_scale / devicePixelRatioF();
}

void QGLMap::wheelEvent(QWheelEvent * e)
{
  float numDegrees = static_cast<float>(e->angleDelta().y()) / -8.0f;

  m_scale *= pow(1.1, numDegrees / 10.0);
  m_fit_scene = false;

  UpdateView();
}

void QGLMap::LoadTexture(Tile * tile)
{
  tile->LoadTexture();
}

void QGLMap::DeleteTexture(Tile * tile)
{
  tile->UnloadTexture();
}

void QGLMap::SetTextureMemory(qint64 bytes)
{
  // Signal that the texture memory size has changed.  The status bar listens
  // to this so that the user can see how much memory the map is using.
  emit SignalMemorySize(bytes);
}

void QGLMap::ChangeCenter(double x, double y)
{
  if (x != 0) {
    m_view_center.setX(x);
  }

  if (y != 0) {
    m_view_center.setY(y);
  }

  UpdateView();
}

void QGLMap::initializeGL()
{
  initializeOpenGLFunctions();
  glClearColor(0.58f, 0.56f, 0.5f, 1);
  glEnable(GL_POINT_SMOOTH);
  glEnable(GL_LINE_SMOOTH);
  glEnable(GL_POLYGON_SMOOTH);
  glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
  glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);
  glHint(GL_POLYGON_SMOOTH_HINT, GL_NICEST);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glDepthFunc(GL_NEVER);
  glDisable(GL_DEPTH_TEST);
  m_initialized = true;
}

void QGLMap::resizeGL(int /*w*/, int /*h*/)
{
  UpdateView();
}

void QGLMap::paintGL()
{
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  if (m_tileView != nullptr) {
    // Qt has already set the viewport.
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(
      m_view_top_left.x(), m_view_bottom_right.x(),
      m_view_bottom_right.y(), m_view_top_left.y(), -0.5f, 0.5f);

    m_tileView->Draw();
  }
}

void QGLMap::mousePressEvent(QMouseEvent * e)
{
  const QPointF mouse_position = mapviz::MouseEventPosition(e);
  m_mouseDownX = mouse_position.x();
  m_mouseDownY = mouse_position.y();
  m_mouseDown = true;

  update();
}

void QGLMap::mouseDoubleClickEvent([[maybe_unused]] QMouseEvent * e)
{
  update();
}

void QGLMap::mouseReleaseEvent([[maybe_unused]] QMouseEvent * e)
{
  m_mouseDown = false;

  update();
}

void QGLMap::mouseMoveEvent(QMouseEvent * e)
{
  if (m_mouseDown) {
    const QPointF mouse_position = mapviz::MouseEventPosition(e);
    MousePan(mouse_position.x(), mouse_position.y());
  }
}

void QGLMap::MousePan(int x, int y)
{
  bool changed = false;
  if (m_mouseDown) {
    double diffX = ((m_mouseDownX - x) * m_scale * m_x_per_y);
    double diffY = ((m_mouseDownY - y) * m_scale);

    if (diffX != 0) {
      m_view_center.setX(m_view_center.x() + diffX);
      m_mouseDownX = x;
      changed = true;
    }
    if (diffY != 0) {
      // y goes down on the screen, and up in the scene.
      m_view_center.setY(m_view_center.y() - diffY);
      m_mouseDownY = y;
      changed = true;
    }
  }

  if (changed) {
    m_fit_scene = false;
    UpdateView();
  }
}

double QGLMap::ClampViewCenter(
  double center, double view_size, double scene_edge1, double scene_edge2)
{
  const double scene_min = std::min(scene_edge1, scene_edge2);
  const double scene_max = std::max(scene_edge1, scene_edge2);
  if (view_size >= scene_max - scene_min) {
    return (scene_min + scene_max) * 0.5;
  }
  return std::clamp(center, scene_min + view_size * 0.5, scene_max - view_size * 0.5);
}

double QGLMap::XUnitsPerYUnit(const std::string & frame, double y)
{
  if (frame != swri_transform_util::_wgs84_frame) {
    return 1.0;
  }
  // Near the poles this would grow without limit.
  return 1.0 / std::max(std::cos(y * M_PI / 180.0), 0.01);
}

double QGLMap::ScaleToFit(
  double view_width, double view_height, double scene_width, double scene_height)
{
  // A window can be laid out with no size before it is shown.
  return std::max(
    scene_width / std::max(view_width, 1.0), scene_height / std::max(view_height, 1.0));
}

void QGLMap::Recenter()
{
  const double view_width = width() * m_scale * m_x_per_y;
  const double view_height = height() * m_scale;

  m_view_center.setX(
    ClampViewCenter(
      m_view_center.x(), view_width, m_scene_top_left.x(), m_scene_bottom_right.x()));
  m_view_center.setY(
    ClampViewCenter(
      m_view_center.y(), view_height, m_scene_top_left.y(), m_scene_bottom_right.y()));

  // As on mapviz's canvas, y goes up, so that north is at the top.
  m_view_top_left.setX(m_view_center.x() - view_width * 0.5);
  m_view_top_left.setY(m_view_center.y() + view_height * 0.5);
  m_view_bottom_right.setX(m_view_center.x() + view_width * 0.5);
  m_view_bottom_right.setY(m_view_center.y() - view_height * 0.5);
}

}  // namespace multires_image
