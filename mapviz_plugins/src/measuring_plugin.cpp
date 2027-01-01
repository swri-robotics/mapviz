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

#include <mapviz_plugins/measuring_plugin.hpp>

// QT libraries
#include <QDateTime>
#include <QMouseEvent>
#include <QPainter>
#include <QBrush>
#include <QCheckBox>
#include <QColor>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFont>
#include <QLabel>
#include <QLineF>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <QTransform>
#include <QWidget>
#include <Qt>

// C++ Libraries
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/qt_mouse_event_compat.hpp>
#include <mapviz/widgets.hpp>
#include "yaml-cpp/yaml.h"

// ROS Libraries
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/frames.h"
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_util.h"
#include <tf2/time.hpp>

// Mapviz Libraries
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::MeasuringPlugin, mapviz::MapvizPlugin)

namespace stu = swri_transform_util;

namespace mapviz_plugins
{
namespace
{
/// @p meters to the nearest millimeter, however long the distance is.
QString DistanceText(double meters)
{
  return QString::number(meters, 'f', 3);
}

/// The distance in meters between two points of @p frame as seen on the map,
/// which is flat: points clicked in different frames can differ in height by as
/// much as the altitude there.
double Distance(const std::string & frame, const tf2::Vector3 & a, const tf2::Vector3 & b)
{
  if (stu::FrameIdsEqual(frame, stu::_wgs84_frame)) {
    // These are degrees.
    return stu::GreatCircleDistance(a, b);
  }
  return std::hypot(b.x() - a.x(), b.y() - a.y());
}
}  // namespace

MeasuringPlugin::MeasuringPlugin()
: MapvizPlugin()
  , ui_()
  , config_widget_(new QWidget())
  , map_canvas_(nullptr)
  , selected_point_(-1)
  , is_mouse_down_(false)
  , mouse_down_time_(0)
  , max_ms_(Q_INT64_C(500))
  , max_distance_(2.0)
{
  ui_.setupUi(config_widget_);
  ui_.main_color->setColor(Qt::black);
  ui_.bkgnd_color->setColor(Qt::white);

  QObject::connect(
    ui_.clear, SIGNAL(clicked()), this,
    SLOT(Clear()));
  QObject::connect(
    ui_.show_measurements, SIGNAL(toggled(bool)), this,
    SLOT(MeasurementsToggled(bool)));
  QObject::connect(
    ui_.show_bkgnd_color, SIGNAL(toggled(bool)), this,
    SLOT(BkgndColorToggled(bool)));
  QObject::connect(
    ui_.font_size, SIGNAL(valueChanged(int)), this,
    SLOT(FontSizeChanged(int)));
  QObject::connect(
    ui_.alpha, SIGNAL(valueChanged(double)), this,
    SLOT(AlphaChanged(double)));
  connect(ui_.main_color, SIGNAL(colorEdited(const QColor&)), this, SLOT(DrawIcon()));

  ui_.measurement->setText(tr("Click on the map. Distance between clicks will appear here"));
  ui_.totaldistance->setText(
    tr("Click on the map. Total distance between clicks will appear here"));
}

MeasuringPlugin::~MeasuringPlugin()
{
  if (map_canvas_) {
    map_canvas_->removeEventFilter(this);
  }
}

void MeasuringPlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    // A line between two points, as on the map.
    QPen pen(ui_.main_color->color());
    pen.setWidth(1);
    painter.setPen(pen);
    painter.drawLine(3, 13, 13, 3);

    pen.setWidth(5);
    pen.setCapStyle(Qt::RoundCap);
    painter.setPen(pen);
    painter.drawPoint(3, 13);
    painter.drawPoint(13, 3);

    icon_->SetPixmap(icon);
  }
}

void MeasuringPlugin::Clear()
{
  vertices_.clear();
  transformed_vertices_.clear();
  measurements_.clear();
  ui_.measurement->setText(tr("Click on the map. Distance between clicks will appear here"));
  ui_.totaldistance->setText(
    tr("Click on the map. Total distance between clicks will appear here"));
}

QWidget * MeasuringPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool MeasuringPlugin::Initialize(QOpenGLWidget * canvas)
{
  map_canvas_ = dynamic_cast<mapviz::MapCanvas *>(canvas);
  map_canvas_->installEventFilter(this);
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  initialized_ = true;
  PrintInfo("OK");

  return true;
}

bool MeasuringPlugin::eventFilter(QObject * /*object*/, QEvent * event)
{
  if (!this->Visible()) {
    RCLCPP_DEBUG(Logger(), "Ignoring mouse event, since measuring plugin is hidden");
    return false;
  }

  switch (event->type()) {
    case QEvent::MouseButtonPress:
      return handleMousePress(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseButtonRelease:
      return handleMouseRelease(dynamic_cast<QMouseEvent *>(event));
    case QEvent::MouseMove:
      return handleMouseMove(dynamic_cast<QMouseEvent *>(event));
    default:
      return false;
  }
}

bool MeasuringPlugin::handleMousePress(QMouseEvent * event)
{
  selected_point_ = -1;
  int closest_point = 0;
  double closest_distance = std::numeric_limits<double>::max();
  QPointF point = mapviz::MouseEventPosition(event);
  RCLCPP_DEBUG(Logger(), "Map point: %f %f", point.x(), point.y());
  for (size_t i = 0; i < transformed_vertices_.size(); i++) {
    const tf2::Vector3 & vertex = transformed_vertices_[i];
    QPointF transformed = map_canvas_->FixedFrameToMapGlCoord(QPointF(vertex.x(), vertex.y()));

    double distance = QLineF(transformed, point).length();

    if (distance < closest_distance) {
      closest_distance = distance;
      closest_point = static_cast<int>(i);
    }
  }
  if (event->button() == Qt::LeftButton) {
    if (closest_distance < 15) {
      selected_point_ = closest_point;
      return true;
    } else {
      is_mouse_down_ = true;
      mouse_down_pos_ = mapviz::MouseEventPosition(event);
      mouse_down_time_ = QDateTime::currentMSecsSinceEpoch();
      return false;
    }
  } else if (event->button() == Qt::RightButton) {
    if (closest_distance < 15) {
      vertices_.erase(vertices_.begin() + closest_point);
      UpdateMeasurements();
      return true;
    }
  }

  // Let other plugins process this event too
  return false;
}

bool MeasuringPlugin::handleMouseRelease(QMouseEvent * event)
{
  if (selected_point_ >= 0 && static_cast<size_t>(selected_point_) < vertices_.size()) {
    vertices_[selected_point_] = VertexAt(mapviz::MouseEventPosition(event));
    UpdateMeasurements();

    selected_point_ = -1;

    return true;
  } else if (is_mouse_down_) {
    const QPointF point = mapviz::MouseEventPosition(event);
    qreal distance = QLineF(mouse_down_pos_, point).length();
    qint64 msecsDiff = QDateTime::currentMSecsSinceEpoch() - mouse_down_time_;

    // Only fire the event if the mouse has moved less than the maximum distance
    // and was held for shorter than the maximum time..  This prevents click
    // events from being fired if the user is dragging the mouse across the map
    // or just holding the cursor in place.
    if (msecsDiff < max_ms_ && distance <= max_distance_) {
      vertices_.push_back(VertexAt(point));
      UpdateMeasurements();
    }
  }
  is_mouse_down_ = false;
  // Let other plugins process this event too
  return false;
}

MeasuringPlugin::Vertex MeasuringPlugin::VertexAt(const QPointF & point) const
{
  const QPointF position = map_canvas_->MapGlCoordToFixedFrame(point);
  return {target_frame_, tf2::Vector3(position.x(), position.y(), 0.0)};
}

void MeasuringPlugin::Transform()
{
  if (!vertices_.empty()) {
    UpdateMeasurements();
  }
}

void MeasuringPlugin::UpdateMeasurements()
{
  transformed_vertices_.clear();
  // The vertices are usually all from the same frame, so its transform is only
  // looked up once.  It starts as the identity, for the fixed frame itself.
  std::string frame = target_frame_;
  stu::Transform transform;
  for (const Vertex & vertex : vertices_) {
    if (vertex.frame != frame) {
      frame = vertex.frame;
      if (!GetTransformWithoutWaiting(frame, tf2::TimePointZero, transform)) {
        transformed_vertices_.clear();
        PrintError("No transform between " + frame + " and " + target_frame_);
        return;
      }
    }
    transformed_vertices_.push_back(transform * vertex.position);
  }

  DistanceCalculation();
}

void MeasuringPlugin::DistanceCalculation()
{
  double distance_instant = -1;   // measurement between last two points
  double distance_sum = 0;  // sum of distance from all points
  measurements_.clear();
  // One measurement per segment, so that measurements_[i] always describes the
  // segment between vertices i and i + 1.  Indexing off the previous vertex
  // rather than tracking it in a sentinel-valued variable keeps that invariant
  // even when a vertex lands exactly on the origin.
  for (size_t i = 1; i < transformed_vertices_.size(); i++) {
    distance_instant = Distance(
      target_frame_, transformed_vertices_[i - 1], transformed_vertices_[i]);
    distance_sum = distance_sum + distance_instant;
    measurements_.push_back(distance_instant);
  }
  measurements_.push_back(distance_sum);

  ui_.measurement->setText(
    distance_instant > 0.0 ? DistanceText(distance_instant) + " meters" : QString());
  ui_.totaldistance->setText(
    distance_sum > 0.0 ? DistanceText(distance_sum) + " meters" : QString());
}

bool MeasuringPlugin::handleMouseMove(QMouseEvent * event)
{
  if (selected_point_ >= 0 && static_cast<size_t>(selected_point_) < vertices_.size()) {
    vertices_[selected_point_] = VertexAt(mapviz::MouseEventPosition(event));
    UpdateMeasurements();
    return true;
  }   // Let other plugins process this event too
  return false;
}

void MeasuringPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  glLineWidth(DevicePixels(1));
  const QColor color = ui_.main_color->color();
  glColor4d(color.redF(), color.greenF(), color.blueF(), ui_.alpha->value() / 2.0);
  glBegin(GL_LINE_STRIP);

  for (const auto & vertex : transformed_vertices_) {
    glVertex2d(vertex.x(), vertex.y());
  }

  glEnd();

  glBegin(GL_LINES);

  glColor4d(color.redF(), color.greenF(), color.blueF(), ui_.alpha->value() / 2.0);

  glEnd();

  // Draw vertices
  glPointSize(DevicePixels(9));
  glBegin(GL_POINTS);

  for (const auto & vertex : transformed_vertices_) {
    glVertex2d(vertex.x(), vertex.y());
  }
  glEnd();

  // Otherwise UpdateMeasurements() has reported the error.
  if (transformed_vertices_.size() == vertices_.size()) {
    PrintInfo("OK");
  }
}

void MeasuringPlugin::Paint(QPainter * painter, double /*x*/, double /*y*/, double /*scale*/)
{
  bool show_measurements = ui_.show_measurements->isChecked();
  if (!show_measurements || transformed_vertices_.empty()) {
    return;
  }

  QTransform tf = painter->worldTransform();
  QFont font("Helvetica", ui_.font_size->value());
  painter->setFont(font);
  painter->save();
  painter->resetTransform();

  // set the draw color for the text to be the same as the rest
  QColor color = ui_.main_color->color();
  double alpha = ui_.alpha->value() * 2.0 < 1.0 ? ui_.alpha->value() * 2.0 : 1.0;
  color.setAlphaF(alpha);
  QPen pen(QBrush(color), 1);
  painter->setPen(pen);

  const QRectF qrect = QRectF(0, 0, 0, 0);
  MeasurementBox mb;
  std::vector<MeasurementBox> tags;

  // (midpoint positioned) measurements
  for (size_t i = 0; i + 1 < transformed_vertices_.size(); i++) {
    const tf2::Vector3 & v1 = transformed_vertices_[i];
    const tf2::Vector3 & v2 = transformed_vertices_[i + 1];

    mb.string = " " + DistanceText(measurements_[i]) + " m ";
    // drawText used here to get correct mb.rect size
    painter->drawText(qrect, 0, mb.string, &mb.rect);
    mb.rect.moveTopLeft(tf.map(QPointF((v1.x() + v2.x()) / 2, (v1.y() + v2.y()) / 2)));
    tags.push_back(mb);
  }
  // (endpoint positioned) total dist
  mb.string = " Total: " + DistanceText(measurements_.back()) + " m ";
  painter->drawText(qrect, 0, mb.string, &mb.rect);
  const tf2::Vector3 & last = transformed_vertices_.back();
  mb.rect.moveTopLeft(tf.map(QPointF(last.x(), last.y())));
  tags.push_back(mb);

  // prevent text overlapping
  for (size_t i = 0; i < tags.size(); i++) {
    for (size_t j = 0; j < tags.size(); j++) {
      if (i != j && tags[i].rect.intersects(tags[j].rect)) {
        QRectF overlap = tags[i].rect.intersected(tags[j].rect);
        if (tags[i].rect.y() > tags[j].rect.y()) {
          tags[i].rect.moveTop(tags[i].rect.y() + overlap.height());
        } else {
          tags[i].rect.moveTop(tags[i].rect.y() - overlap.height());
        }
      }
    }
  }

  // paint tags
  for (const auto & tag : tags) {
    if (ui_.show_bkgnd_color->isChecked()) {
      color = ui_.bkgnd_color->color();
      color.setAlphaF(ui_.alpha->value());
      painter->fillRect(tag.rect, color);
      painter->drawRect(tag.rect);
    }
    painter->drawText(tag.rect, tag.string);
  }
  painter->restore();
}

void MeasuringPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  if (const auto color = ReadSetting<std::string>(node, "main_color")) {
    ui_.main_color->setColor(QColor(color->c_str()));
  }

  if (const auto color = ReadSetting<std::string>(node, "bkgnd_color")) {
    ui_.bkgnd_color->setColor(QColor(color->c_str()));
  }

  if (const auto show_bkgnd_color = ReadSetting<bool>(node, "show_bkgnd_color")) {
    ui_.show_bkgnd_color->setChecked(*show_bkgnd_color);
    BkgndColorToggled(*show_bkgnd_color);
  }

  if (const auto show_measurements = ReadSetting<bool>(node, "show_measurements")) {
    ui_.show_measurements->setChecked(*show_measurements);
    MeasurementsToggled(*show_measurements);
  }

  if (const auto font_size = ReadSetting<int>(node, "font_size")) {
    ui_.font_size->setValue(*font_size);
    FontSizeChanged(*font_size);
  }

  if (const auto alpha = ReadSetting<double>(node, "alpha")) {
    ui_.alpha->setValue(*alpha);
    AlphaChanged(*alpha);
  }
}

void MeasuringPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key
          << "main_color"
          << YAML::Value
          << ui_.main_color->color().name().toStdString();
  emitter << YAML::Key
          << "bkgnd_color"
          << YAML::Value
          << ui_.bkgnd_color->color().name().toStdString();
  emitter << YAML::Key << "show_bkgnd_color" << YAML::Value << ui_.show_bkgnd_color->isChecked();
  emitter << YAML::Key << "show_measurements" << YAML::Value << ui_.show_measurements->isChecked();
  emitter << YAML::Key << "font_size" << YAML::Value << ui_.font_size->value();
  emitter << YAML::Key << "alpha" << YAML::Value << ui_.alpha->value();
}

void MeasuringPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message, 1.0);
}

void MeasuringPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message, 1.0);
}

void MeasuringPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message, 1.0);
}

}   // namespace mapviz_plugins
