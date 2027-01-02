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

#ifndef MAPVIZ__MAP_CANVAS_HPP_
#define MAPVIZ__MAP_CANVAS_HPP_

// QT libraries
#include <QOpenGLFunctions_1_5>
#include <QOpenGLWidget>
#include <QMouseEvent>  // IWYU pragma: keep
#include <QWheelEvent>  // IWYU pragma: keep
#include <QColor>
#include <QSize>
#include <QTimer>
#include <QEvent>  // IWYU pragma: keep
#include <QKeyEvent>  // IWYU pragma: keep
#include <QObject>
#include <QPainter>
#include <QPointF>
#include <QString>  // IWYU pragma: keep
#include <QTransform>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <list>
#include <memory>
#include <string>
#include <vector>  // IWYU pragma: keep

// ROS libraries
#include <rclcpp/rclcpp.hpp>  // IWYU pragma: keep
#include <tf2/transform_datatypes.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // IWYU pragma: keep
#include <tf2_ros/transform_listener.hpp>  // IWYU pragma: keep
#include <mapviz/lean_25d.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>

namespace mapviz
{
class MapCanvas : public QOpenGLWidget, protected QOpenGLFunctions_1_5
{
  Q_OBJECT

public:
  explicit MapCanvas(QWidget * parent = nullptr);
  ~MapCanvas() override;

  void InitializeTf(std::shared_ptr<tf2_ros::Buffer> tf);

  void AddPlugin(MapvizPluginPtr plugin, int order);
  void RemovePlugin(MapvizPluginPtr plugin);
  void SetFixedFrame(const std::string & frame);
  void SetTargetFrame(const std::string & frame);
  void ToggleFixOrientation(bool on);
  void ToggleRotate90(bool on);
  void ToggleEnableAntialiasing(bool on);
  void ToggleUseLatestTransforms(bool on);
  void UpdateView();
  void ReorderDisplays();
  void ResetLocation();
  QPointF MapGlCoordToFixedFrame(const QPointF & point);
  QPointF FixedFrameToMapGlCoord(const QPointF & point);

  double frameRate() const;

  float ViewScale() const {return view_scale_;}
  float OffsetX() const {return offset_x_;}
  float OffsetY() const {return offset_y_;}

  void setCanvasAbleToMove(bool assigning)
  {
    canvas_able_to_move_ = assigning;
  }

  void leaveEvent(QEvent * e) override;

  void SetViewScale(float scale)
  {
    view_scale_ = ClampViewScale(scale);
    UpdateView();
  }

  float MinViewScale() const {return min_view_scale_;}
  float MaxViewScale() const {return max_view_scale_;}

  // Set the zoom limits, in meters per pixel.  A limit that is not positive,
  // not finite, or that would invert the range is rejected with an error and
  // leaves the existing limit in place.  The current view scale is re-clamped
  // into the new range.
  void SetMinViewScale(float scale);
  void SetMaxViewScale(float scale);

  void SetOffsetX(float x)
  {
    offset_x_ = x;
    UpdateView();
  }

  void SetOffsetY(float y)
  {
    offset_y_ = y;
    UpdateView();
  }

  void SetBackground(const QColor & color)
  {
    bg_color_ = color;
    update();
  }

  /**
   * How far displays drawn in 2.5D move things up the screen, as a fraction
   * of their height: one setting shared by all of them.  See lean_25d.hpp.
   */
  double Lean() const {return lean_;}

  // Set the lean, clamped to 0..MAX_LEAN.  A value that isn't finite is
  // ignored.  Emits LeanChanged() and redraws if it changes.
  void SetLean(double lean);

  /**
   * The size of a captured frame, in device pixels, which differ from the
   * widget's size on a scaled screen.
   */
  QSize CaptureSize() const
  {
    return size() * devicePixelRatioF();
  }

Q_SIGNALS:
  void Hover(double x, double y, double scale);
  void LeanChanged(double lean);

public Q_SLOTS:
  void setFrameRate(const double fps);

protected:
  void initializeGL() override;
  /// Has every display free what it made in the canvas's OpenGL context, which
  /// is about to go away.
  void ReleaseDisplaysGl();
  void initGlBlending();
  void applyAntialiasingState();
  void pushGlMatrices();
  void popGlMatrices();
  void resizeGL(int w, int h) override;
  void paintGL() override;
  void wheelEvent(QWheelEvent * e) override;
  void mousePressEvent(QMouseEvent * e) override;
  void mouseReleaseEvent(QMouseEvent * e) override;
  void mouseMoveEvent(QMouseEvent * e) override;
  void keyPressEvent(QKeyEvent * e) override;

  void Recenter();
  void TransformTarget(QPainter * painter);
  // Looks up the target frame's transform into transform_.  Returns false,
  // and logs why, if there is none.
  bool LookUpTargetTransform();
  // Sets transform_ to how the target frame is shown in the fixed frame, or to
  // the identity if there is no target frame or no transform to it.
  void UpdateTargetTransform();
  void Zoom(float factor);

  bool canvas_able_to_move_ = true;

  bool initialized_;
  bool fix_orientation_;
  bool rotate_90_;
  bool enable_antialiasing_;

  QTimer frame_rate_timer_;

  QColor bg_color_;
  double lean_ = DEFAULT_LEAN;

  Qt::MouseButton mouse_button_;
  bool mouse_pressed_;
  // In fractions of a pixel, which is how the mouse moves with display scaling.
  double mouse_x_;
  double mouse_y_;
  // Used when right-click dragging to zoom
  double mouse_previous_y_;

  bool mouse_hovering_;
  double mouse_hover_x_;
  double mouse_hover_y_;

  // Offset based on previous mouse drags
  double offset_x_;
  double offset_y_;

  // Offset based on current mouse drag
  double drag_x_;
  double drag_y_;

  float ClampViewScale(float scale) const;

  // The center of the view
  float view_center_x_;
  float view_center_y_;

  // View scale in meters per pixel
  float view_scale_;

  // Bounds on view_scale_, in meters per pixel.  Every write to view_scale_
  // goes through SetViewScale(), so these bound the zoom no matter which
  // plugins are loaded.  The defaults are deliberately far outside any usable
  // range; they exist to keep the scale finite and non-zero, not to second
  // guess the user.  Tighten them to restrict how far the view can zoom.
  float min_view_scale_;
  float max_view_scale_;

  // The bounds of the view
  float view_left_;
  float view_right_;
  float view_top_;
  float view_bottom_;

  // The bounds of the scene
  float scene_left_;
  float scene_right_;
  float scene_top_;
  float scene_bottom_;

  std::string fixed_frame_;
  std::string target_frame_;

  std::shared_ptr<tf2_ros::Buffer> tf_buf_;
  tf2::Stamped<tf2::Transform> transform_;
  QTransform qtransform_;
  std::list<MapvizPluginPtr> plugins_;
};
}   // namespace mapviz

#endif  // MAPVIZ__MAP_CANVAS_HPP_
