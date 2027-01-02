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

#include <mapviz/map_canvas.hpp>

#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QPainter>
#include <QPoint>
#include <QSurfaceFormat>
#include <QWheelEvent>
#include <QtGlobal>

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <list>
#include <memory>
#include <string>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <mapviz/desktop_opengl.hpp>
#include <mapviz/lean_25d.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/qt_mouse_event_compat.hpp>
#include <mapviz/status_label.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_math_util/constants.h"
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace mapviz
{
namespace
{
// Default bounds on the view scale, in meters per pixel.  At 1e-5 a 1000 pixel
// wide window spans a centimeter; at 1e5 it spans about two and a half times
// the circumference of the earth.  Neither end is a view anyone can use, so
// these change nothing in practice; they keep view_scale_ finite and non-zero
// so that the 1.0 / view_scale_ taken in UpdateView() stays representable.
constexpr float kDefaultMinViewScale = 1.0e-5f;
constexpr float kDefaultMaxViewScale = 1.0e5f;

// The least time between two log lines about the target frame's transform.
constexpr int kTransformLogPeriodMs = 1000;

QSurfaceFormat CreateMapCanvasFormat(bool enable_antialiasing)
{
  QSurfaceFormat format = DesktopOpenGlFormat();
  format.setSwapBehavior(QSurfaceFormat::DoubleBuffer);
  // If antialiasing is used, use 4 samples per pixel
  format.setSamples(enable_antialiasing ? 4 : 0);
  return format;
}
}  // namespace

bool compare_plugins(MapvizPluginPtr a, MapvizPluginPtr b)
{
  return a->DrawOrder() < b->DrawOrder();
}

/**
 * Convenience method for generating a geometry_msgs::msg::PointStamped in one line,
 * since we do this a few times.
 * @param x
 * @param y
 * @param z
 * @return
 */
geometry_msgs::msg::PointStamped make_point_stamped(double x, double y, double z)
{
  geometry_msgs::msg::PointStamped point;
  point.point.x = x;
  point.point.y = y;
  point.point.z = z;
  return point;
}

/**
 * Convenience method for converting a tf2::Stamped<tf2::Transform> object into
 * the equivalent ROS message.
 * @param transform The source object
 * @return That tf as a ROS message
 */
auto tf2_to_msg(const tf2::Stamped<tf2::Transform> & transform)
{
  return tf2::toMsg(transform);
}

MapCanvas::MapCanvas(QWidget * parent)
: QOpenGLWidget(parent),
  initialized_(false),
  fix_orientation_(false),
  rotate_90_(false),
  enable_antialiasing_(true),
  mouse_button_(Qt::NoButton),
  mouse_pressed_(false),
  mouse_x_(0),
  mouse_y_(0),
  mouse_previous_y_(0),
  mouse_hovering_(false),
  mouse_hover_x_(0),
  mouse_hover_y_(0),
  offset_x_(0),
  offset_y_(0),
  drag_x_(0),
  drag_y_(0),
  view_center_x_(0),
  view_center_y_(0),
  view_scale_(1),
  min_view_scale_(kDefaultMinViewScale),
  max_view_scale_(kDefaultMaxViewScale),
  view_left_(-25),
  view_right_(25),
  view_top_(10),
  view_bottom_(-10),
  scene_left_(-10),
  scene_right_(10),
  scene_top_(10),
  scene_bottom_(-10)
{
  RCLCPP_INFO(rclcpp::get_logger("mapviz"), "View scale: %f meters/pixel", view_scale_);
  UseDesktopOpenGlForWindows();
  setFormat(CreateMapCanvasFormat(enable_antialiasing_));
  setMouseTracking(true);
  // The mouse can move over the canvas before it is first drawn.
  transform_.setIdentity();

  QObject::connect(&frame_rate_timer_, SIGNAL(timeout()), this, SLOT(update()));
  setFrameRate(50.0);
  frame_rate_timer_.start();
  setFocusPolicy(Qt::StrongFocus);
}

MapCanvas::~MapCanvas()
{
  // ~QOpenGLWidget() destroys the context, when there is no MapCanvas left to
  // handle it.
  if (context() != nullptr) {
    QObject::disconnect(context(), nullptr, this, nullptr);
  }
}

void MapCanvas::InitializeTf(std::shared_ptr<tf2_ros::Buffer> tf)
{
  tf_buf_ = tf;
}

void MapCanvas::initializeGL()
{
  initializeOpenGLFunctions();

  glClearColor(0.58f, 0.56f, 0.5f, 1);
  applyAntialiasingState();
  initGlBlending();

  // This runs again for each new context, such as when the canvas moves to
  // another window.
  QObject::connect(
    context(), &QOpenGLContext::aboutToBeDestroyed, this, &MapCanvas::ReleaseDisplaysGl);

  initialized_ = true;
}

void MapCanvas::ReleaseDisplaysGl()
{
  makeCurrent();
  for (const MapvizPluginPtr & plugin : plugins_) {
    plugin->ReleaseGl();
  }
  doneCurrent();
}

void MapCanvas::applyAntialiasingState()
{
  if (enable_antialiasing_) {
    glEnable(GL_MULTISAMPLE);
    glEnable(GL_POINT_SMOOTH);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_POLYGON_SMOOTH);
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    glHint(GL_POINT_SMOOTH_HINT, GL_NICEST);
    glHint(GL_POLYGON_SMOOTH_HINT, GL_NICEST);
  } else {
    glDisable(GL_MULTISAMPLE);
    glDisable(GL_POINT_SMOOTH);
    glDisable(GL_LINE_SMOOTH);
    glDisable(GL_POLYGON_SMOOTH);
  }
}

void MapCanvas::initGlBlending()
{
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glDepthFunc(GL_NEVER);
  glDisable(GL_DEPTH_TEST);
}

void MapCanvas::resizeGL(int /*w*/, int /*h*/)
{
  UpdateView();
}

void MapCanvas::paintGL()
{
  QPainter p(this);
  p.setRenderHints(
    QPainter::Antialiasing |
    QPainter::TextAntialiasing |
    QPainter::SmoothPixmapTransform,
    enable_antialiasing_);
  p.beginNativePainting();
  // .beginNativePainting() disables blending and clears a handful of other
  // values that we need to manually reset.
  applyAntialiasingState();
  initGlBlending();
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  // QPainter put its own transform here.  On a scaled (HiDPI) screen it contains
  // that scale, which UpdateView() already covers with the viewport.
  glLoadIdentity();

  glClearColor(bg_color_.redF(), bg_color_.greenF(), bg_color_.blueF(), 1.0f);
  UpdateView();
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  TransformTarget(&p);

  // Draw test pattern.  Line widths are in device pixels.
  glLineWidth(static_cast<GLfloat>(3 * devicePixelRatioF()));
  glBegin(GL_LINES);
  // Red line to the right
  glColor3f(1, 0, 0);
  glVertex2f(0, 0);
  glVertex2f(20, 0);

  // Green line to the top
  glColor3f(0, 1, 0);
  glVertex2f(0, 0);
  glVertex2f(0, 20);
  glEnd();

  std::list<MapvizPluginPtr>::iterator it;
  for (it = plugins_.begin(); it != plugins_.end(); ++it) {
    // Before we let a plugin do any drawing, push all matrices and attributes.
    // This helps to ensure that plugins can't accidentally mess something up
    // for the next plugin.
    pushGlMatrices();

    (*it)->DrawPlugin(view_center_x_, view_center_y_, view_scale_);

    if ((*it)->SupportsPainting()) {
      p.endNativePainting();
      (*it)->PaintPlugin(&p, view_center_x_, view_center_y_, view_scale_);
      p.beginNativePainting();
      initGlBlending();
    }

    popGlMatrices();
  }

  glMatrixMode(GL_MODELVIEW);
  glPopMatrix();
  p.endNativePainting();
}

void MapCanvas::pushGlMatrices()
{
  glMatrixMode(GL_TEXTURE);
  glPushMatrix();
  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glPushAttrib(GL_ALL_ATTRIB_BITS);
}

void MapCanvas::popGlMatrices()
{
  glPopAttrib();
  glMatrixMode(GL_MODELVIEW);
  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_TEXTURE);
  glPopMatrix();
}

void MapCanvas::wheelEvent(QWheelEvent * e)
{
  // Touchpads and high-resolution wheels send steps of less than a degree,
  // which is 8 of these units.
  float numDegrees = static_cast<float>(e->angleDelta().y()) / -8.0f;

  Zoom(numDegrees / 10.0);
}

void MapCanvas::Zoom(float factor)
{
  SetViewScale(view_scale_ * std::pow(1.1f, factor));
}

float MapCanvas::ClampViewScale(float scale) const
{
  if (!std::isfinite(scale) || scale <= 0.0f) {
    RCLCPP_ERROR(rclcpp::get_logger("mapviz"), "Invalid view scale: %f meters/pixel", scale);
    return view_scale_;
  }

  return std::min(max_view_scale_, std::max(min_view_scale_, scale));
}

void MapCanvas::SetLean(double lean)
{
  if (!std::isfinite(lean)) {
    return;
  }
  lean = std::clamp(lean, 0.0, MAX_LEAN);
  if (lean == lean_) {
    return;
  }
  lean_ = lean;
  Q_EMIT LeanChanged(lean_);
  update();
}

void MapCanvas::SetMinViewScale(float scale)
{
  if (!std::isfinite(scale) || scale <= 0.0f || scale > max_view_scale_) {
    RCLCPP_ERROR(
      rclcpp::get_logger("mapviz"),
      "Invalid minimum view scale: %f meters/pixel", scale);
    return;
  }

  min_view_scale_ = scale;
  SetViewScale(view_scale_);
}

void MapCanvas::SetMaxViewScale(float scale)
{
  if (!std::isfinite(scale) || scale <= 0.0f || scale < min_view_scale_) {
    RCLCPP_ERROR(
      rclcpp::get_logger("mapviz"),
      "Invalid maximum view scale: %f meters/pixel", scale);
    return;
  }

  max_view_scale_ = scale;
  SetViewScale(view_scale_);
}

void MapCanvas::mousePressEvent(QMouseEvent * e)
{
  const QPointF mouse_position = MouseEventPosition(e);
  mouse_x_ = mouse_position.x();
  mouse_y_ = mouse_position.y();
  mouse_previous_y_ = mouse_y_;
  // This can be a second button, pressed during a drag.
  offset_x_ += drag_x_;
  offset_y_ += drag_y_;
  drag_x_ = 0;
  drag_y_ = 0;
  mouse_pressed_ = true;
  mouse_button_ = e->button();
}

void MapCanvas::keyPressEvent(QKeyEvent * event)
{
  std::list<MapvizPluginPtr>::iterator it;
  for (it = plugins_.begin(); it != plugins_.end(); ++it) {
    (*it)->event(event);
  }
}

QPointF MapCanvas::MapGlCoordToFixedFrame(const QPointF & point)
{
  bool invertible = true;
  return qtransform_.inverted(&invertible).map(point);
}

QPointF MapCanvas::FixedFrameToMapGlCoord(const QPointF & point)
{
  return qtransform_.map(point);
}

void MapCanvas::mouseReleaseEvent([[maybe_unused]] QMouseEvent * e)
{
  mouse_button_ = Qt::NoButton;
  mouse_pressed_ = false;
  offset_x_ += drag_x_;
  offset_y_ += drag_y_;
  drag_x_ = 0;
  drag_y_ = 0;
}

void MapCanvas::mouseMoveEvent(QMouseEvent * e)
{
  const QPointF mouse_position = MouseEventPosition(e);

  if (mouse_pressed_ && canvas_able_to_move_) {
    double diff;
    switch (mouse_button_) {
      case Qt::LeftButton:
      case Qt::MiddleButton:
        if (((mouse_x_ - mouse_position.x()) != 0 || (mouse_y_ - mouse_position.y()) != 0)) {
          drag_x_ = -((mouse_x_ - mouse_position.x()) * view_scale_);
          drag_y_ = ((mouse_y_ - mouse_position.y()) * view_scale_);
        }
        break;
      case Qt::RightButton:
        diff = mouse_position.y() - mouse_previous_y_;
        if (diff != 0) {
          Zoom((static_cast<float>(diff)) / 10.0f);
        }
        mouse_previous_y_ = mouse_position.y();
        break;
      default:
        // Unexpected mouse button
        break;
    }
  }

  double center_x = -offset_x_ - drag_x_;
  double center_y = -offset_y_ - drag_y_;
  double x = center_x + (mouse_position.x() - width() / 2.0) * view_scale_;
  double y = center_y + (height() / 2.0 - mouse_position.y()) * view_scale_;

  geometry_msgs::msg::PointStamped point_in = make_point_stamped(x, y, 0.0);
  geometry_msgs::msg::PointStamped point_out;

  auto tfm_temp = tf2_to_msg(transform_);
  tf2::doTransform(point_in, point_out, tfm_temp);

  mouse_hovering_ = true;
  mouse_hover_x_ = mouse_position.x();
  mouse_hover_y_ = mouse_position.y();

  Q_EMIT Hover(point_out.point.x, point_out.point.y, view_scale_);
}

void MapCanvas::leaveEvent([[maybe_unused]] QEvent * e)
{
  mouse_hovering_ = false;
  Q_EMIT Hover(0, 0, 0);
}

void MapCanvas::SetFixedFrame(const std::string & frame)
{
  fixed_frame_ = frame;
  std::list<MapvizPluginPtr>::iterator it;
  for (it = plugins_.begin(); it != plugins_.end(); ++it) {
    (*it)->SetTargetFrame(frame);
  }
}

void MapCanvas::SetTargetFrame(const std::string & frame)
{
  offset_x_ = 0;
  offset_y_ = 0;
  drag_x_ = 0;
  drag_y_ = 0;

  target_frame_ = frame;
}

void MapCanvas::ToggleFixOrientation(bool on)
{
  fix_orientation_ = on;
}

void MapCanvas::ToggleRotate90(bool on)
{
  rotate_90_ = on;
}

void MapCanvas::ToggleEnableAntialiasing(bool on)
{
  enable_antialiasing_ = on;
  update();
}

void MapCanvas::ToggleUseLatestTransforms(bool on)
{
  std::list<MapvizPluginPtr>::iterator it;
  for (it = plugins_.begin(); it != plugins_.end(); ++it) {
    (*it)->SetUseLatestTransforms(on);
  }
}

void MapCanvas::AddPlugin(MapvizPluginPtr plugin, int)
{
  plugins_.push_back(plugin);
}

void MapCanvas::RemovePlugin(MapvizPluginPtr plugin)
{
  plugin->Shutdown();
  plugins_.remove(plugin);
}

bool MapCanvas::LookUpTargetTransform()
{
  try {
    const auto transform = tf_buf_->lookupTransform(
      fixed_frame_,
      target_frame_,
      tf2::TimePointZero);
    tf2::fromMsg(transform, transform_);
    return true;
  } catch (const tf2::TransformException & e) {
    // This runs every frame, and for a loop in the TF tree the message lists
    // every frame in the tree.
    static rclcpp::Clock log_clock(RCL_STEADY_TIME);
    RCLCPP_ERROR_THROTTLE(
      rclcpp::get_logger("mapviz"), log_clock, kTransformLogPeriodMs,
      "%s", ShortStatus(e.what()).c_str());
  } catch (...) {
    static rclcpp::Clock log_clock(RCL_STEADY_TIME);
    RCLCPP_ERROR_THROTTLE(
      rclcpp::get_logger("mapviz"), log_clock, kTransformLogPeriodMs,
      "Error looking up transform");
  }
  return false;
}

void MapCanvas::UpdateTargetTransform()
{
  if (!tf_buf_ || fixed_frame_.empty() || target_frame_.empty() || target_frame_ == "<none>" ||
    !LookUpTargetTransform())
  {
    // The map is drawn in the fixed frame.
    transform_.setIdentity();
    return;
  }

  // If the viewer orientation is fixed don't rotate the center point.
  if (fix_orientation_) {
    transform_.setRotation(tf2::Transform::getIdentity().getRotation());
  }

  if (rotate_90_) {
    tf2::Quaternion yaw90;
    yaw90.setRPY(0, 0, -swri_math_util::_half_pi);
    transform_.setRotation(yaw90 * transform_.getRotation());
  }
}

void MapCanvas::TransformTarget(QPainter * painter)
{
  glTranslatef(offset_x_ + drag_x_, offset_y_ + drag_y_, 0);
  // In order for plugins drawing with a QPainter to be able to use the same coordinates
  // as plugins using drawing using native GL commands, we have to replicate the
  // GL transforms using a QTransform.  Note that a QPainter's coordinate system is
  // flipped on the Y axis relative to OpenGL's.
  qtransform_ = qtransform_.translate(offset_x_ + drag_x_, -(offset_y_ + drag_y_));

  view_center_x_ = -offset_x_ - drag_x_;
  view_center_y_ = -offset_y_ - drag_y_;

  UpdateTargetTransform();

  double roll, pitch, yaw;
  transform_.getBasis().getRPY(roll, pitch, yaw);

  glRotatef(-yaw * 57.2957795, 0, 0, 1);
  qtransform_ = qtransform_.rotateRadians(yaw);

  glTranslatef(-transform_.getOrigin().getX(), -transform_.getOrigin().getY(), 0);
  qtransform_ = qtransform_.translate(
    -transform_.getOrigin().getX(),
    transform_.getOrigin().getY());

  geometry_msgs::msg::PointStamped point =
    make_point_stamped(view_center_x_, view_center_y_, 0.0);
  geometry_msgs::msg::PointStamped center;

  auto tfm_temp = tf2_to_msg(transform_);
  tf2::doTransform(point, center, tfm_temp);

  view_center_x_ = center.point.x;
  view_center_y_ = center.point.y;

  qtransform_ = qtransform_.scale(1, -1);
  painter->setWorldTransform(qtransform_, false);

  if (mouse_hovering_) {
    double center_x = -offset_x_ - drag_x_;
    double center_y = -offset_y_ - drag_y_;
    double x = center_x + (mouse_hover_x_ - width() / 2.0) * view_scale_;
    double y = center_y + (height() / 2.0 - mouse_hover_y_) * view_scale_;

    geometry_msgs::msg::PointStamped hover_in = make_point_stamped(x, y, 0.0);
    geometry_msgs::msg::PointStamped hover_out;

    tf2::doTransform(hover_in, hover_out, tfm_temp);

    Q_EMIT Hover(hover_out.point.x, hover_out.point.y, view_scale_);
  }
}

void MapCanvas::UpdateView()
{
  if (initialized_) {
    Recenter();

    const qreal device_pixel_ratio = devicePixelRatioF();
    glViewport(
      0,
      0,
      static_cast<GLsizei>(width() * device_pixel_ratio),
      static_cast<GLsizei>(height() * device_pixel_ratio));
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(view_left_, view_right_, view_top_, view_bottom_, -0.5f, 0.5f);

    qtransform_ = QTransform::fromTranslate(width() / 2.0, height() / 2.0).
      scale(1.0 / view_scale_, 1.0 / view_scale_);
  }
}

void MapCanvas::ResetLocation()
{
  SetTargetFrame(target_frame_);
  SetViewScale(1.0);
}

void MapCanvas::ReorderDisplays()
{
  plugins_.sort(compare_plugins);
}

void MapCanvas::Recenter()
{
  // Recalculate the bounds of the view
  view_left_ = -(width() * view_scale_ * 0.5);
  view_top_ = -(height() * view_scale_ * 0.5);
  view_right_ = (width() * view_scale_ * 0.5);
  view_bottom_ = (height() * view_scale_ * 0.5);
}

void MapCanvas::setFrameRate(const double fps)
{
  if (fps <= 0.0) {
    RCLCPP_ERROR(rclcpp::get_logger("mapviz"), "Invalid frame rate: %f", fps);
    return;
  }

  frame_rate_timer_.setInterval(1000.0 / fps);
}

double MapCanvas::frameRate() const
{
  return 1000.0 / frame_rate_timer_.interval();
}
}  // namespace mapviz
