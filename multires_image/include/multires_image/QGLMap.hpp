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

#ifndef MULTIRES_IMAGE__QGLMAP_HPP_
#define MULTIRES_IMAGE__QGLMAP_HPP_

// QT libraries
#include <QOpenGLFunctions_1_1>
#include <QOpenGLWidget>
#include <QObject>
#include <QWidget>
#include <QtGlobal>

// C++ standard libraries
#include <memory>
#include <string>

// QT auto-generated headers
#include "ui_QGLMap.h"
#include <multires_image/tile.hpp>
#include <multires_image/tile_view.hpp>
#include <multires_image/tile_set.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace multires_image
{
class QGLMap : public QOpenGLWidget, protected QOpenGLFunctions_1_1
{
  Q_OBJECT

public:
  explicit QGLMap(QWidget * parent = 0);
  ~QGLMap() override;

  void Exit();
  void UpdateView();
  /// Shows @p tiles, which have to exist until RemoveTiles() is called or this
  /// is deleted.
  void SetTiles(TileSet * tiles);
  /// Stops showing and loading the tiles, so that they can be deleted.
  void RemoveTiles();

  tf2::Vector3 SceneCenter() {return m_scene_center;}
  tf2::Vector3 ViewCenter() {return m_view_center;}

  /// Where to center a view @p view_size wide, along one axis, to keep it
  /// inside the scene between @p scene_edge1 and @p scene_edge2 (in either
  /// order), or centered on the scene when the scene is smaller than the view.
  static double ClampViewCenter(
    double center, double view_size, double scene_edge1, double scene_edge2);

  /// How many units in x cover the same distance on the ground as one unit in y,
  /// for a scene in @p frame that is centered at @p y.  A degree of longitude is
  /// shorter than one of latitude, except at the equator.
  static double XUnitsPerYUnit(const std::string & frame, double y);

  /// The scale, in scene units per pixel, that shows a whole scene of
  /// @p scene_width by @p scene_height units in a view that many pixels in size.
  static double ScaleToFit(
    double view_width, double view_height, double scene_width, double scene_height);

signals:
  void SignalZoomChange(double z);
  void SignalViewChange(double x1, double y1, double x2, double y2);
  void SignalMemorySize(qint64 bytes);

public slots:
  void LoadTexture(Tile * tile);
  void DeleteTexture(Tile * tile);
  void ChangeCenter(double x, double y);
  void SetTextureMemory(qint64 bytes);

protected:
  void initializeGL() override;
  void resizeGL(int w, int h) override;
  void paintGL() override;
  void mousePressEvent(QMouseEvent * e) override;
  void mouseDoubleClickEvent(QMouseEvent * e) override;
  void mouseReleaseEvent(QMouseEvent * e) override;
  void mouseMoveEvent(QMouseEvent * e) override;
  void wheelEvent(QWheelEvent * e) override;

private:
  /// The unit test's, which checks that the tile view is deleted.
  friend class QGLMapTest;

  Ui::QGLMapClass ui;

  bool m_initialized;

  /// Scene units per logical pixel, in y.
  double m_scale;
  /// See XUnitsPerYUnit().
  double m_x_per_y;
  /// Whether to keep showing the whole scene, until the user zooms or pans.
  bool m_fit_scene;

  bool m_mouseDown;
  int m_mouseDownX;
  int m_mouseDownY;

  std::unique_ptr<TileView> m_tileView;

  tf2::Vector3 m_view_top_left;
  tf2::Vector3 m_view_bottom_right;
  tf2::Vector3 m_view_center;

  /// The smallest area, along the axes, that holds the whole image.  As in the
  /// view, y goes up.
  tf2::Vector3 m_scene_top_left;
  tf2::Vector3 m_scene_bottom_right;
  tf2::Vector3 m_scene_center;

  void Recenter();
  /// Tells the tile view what is in view.
  void UpdateTiles();
  /// The view scale in scene units per device pixel, in y.
  double DeviceScale() const;
  void MousePan(int x, int y);
};
}  // namespace multires_image

#endif  // MULTIRES_IMAGE__QGLMAP_HPP_
