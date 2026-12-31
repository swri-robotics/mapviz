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

#include <mapviz_plugins/route_plugin.hpp>

// QT libraries
#include <QColor>
#include <QComboBox>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QSlider>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <mapviz_plugins/default_colors.hpp>
#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include "swri_route_util/util.h"
#include <marti_nav_msgs/msg/route.hpp>
#include "swri_route_util/route.h"
#include "swri_route_util/route_point_inline.h"
#include "swri_transform_util/transform.h"
#include "yaml-cpp/yaml.h"
#include <mapviz/color_button.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "swri_route_util/route_point.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::RoutePlugin, mapviz::MapvizPlugin)

namespace sru = swri_route_util;
namespace stu = swri_transform_util;

namespace mapviz_plugins
{
RoutePlugin::RoutePlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  draw_style_(LINES),
  topic_(""),
  qos_(rmw_qos_profile_default),
  position_topic_(""),
  position_qos_(rmw_qos_profile_default)
{
  ui_.setupUi(config_widget_);

  ui_.color->setColor(DefaultDrawColor());
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);
  QObject::connect(
    ui_.selecttopic, SIGNAL(clicked()), this,
    SLOT(SelectTopic()));
  QObject::connect(
    ui_.topic, SIGNAL(editingFinished()), this,
    SLOT(TopicEdited()));
  QObject::connect(
    ui_.selectpositiontopic, SIGNAL(clicked()), this,
    SLOT(SelectPositionTopic()));
  QObject::connect(
    ui_.positiontopic, SIGNAL(editingFinished()), this,
    SLOT(PositionTopicEdited()));
  QObject::connect(
    ui_.drawstyle, SIGNAL(textActivated(QString)), this,
    SLOT(SetDrawStyle(QString)));

  QObject::connect(
    ui_.color, SIGNAL(colorEdited(const QColor&)), this,
    SLOT(DrawIcon()));
}

void RoutePlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen(ui_.color->color());

    if (draw_style_ == POINTS) {
      pen.setWidth(7);
      pen.setCapStyle(Qt::RoundCap);
      painter.setPen(pen);
      painter.drawPoint(8, 8);
    } else if (draw_style_ == LINES) {
      pen.setWidth(3);
      pen.setCapStyle(Qt::FlatCap);
      painter.setPen(pen);
      painter.drawLine(1, 14, 14, 1);
    }

    icon_->SetPixmap(icon);
  }
}

void RoutePlugin::SetDrawStyle(QString style)
{
  if (style == "lines") {
    draw_style_ = LINES;
  } else if (style == "points") {
    draw_style_ = POINTS;
  }
  DrawIcon();
}

void RoutePlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "marti_nav_msgs/msg/Route",
    qos_);

  if (!topic.empty()) {
    connectRouteCallback(topic, qos);
  }
}

void RoutePlugin::SelectPositionTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "marti_nav_msgs/msg/RoutePosition",
    position_qos_);

  if (!topic.empty()) {
    connectPositionCallback(topic, qos);
  }
}

void RoutePlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectRouteCallback(topic, qos_);
}

void RoutePlugin::connectRouteCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    src_route_ = sru::Route();
    route_sub_.reset();
    topic_ = topic;
    qos_ = qos;
    if (!topic.empty()) {
      // Subscribe() delivers each message to handleRoute() on the GUI
      // thread, where plugin state may be touched without locking.
      Subscribe<marti_nav_msgs::msg::Route>(
        topic_, qos, route_sub_,
        [this](marti_nav_msgs::msg::Route::ConstSharedPtr msg) {
          handleRoute(msg);
        });

      RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
    }
  }
}

void RoutePlugin::PositionTopicEdited()
{
  std::string topic = ui_.positiontopic->text().trimmed().toStdString();
  connectPositionCallback(topic, position_qos_);
}

void RoutePlugin::connectPositionCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.positiontopic->setText(QString::fromStdString(topic));
  if ((topic != position_topic_) || !qosEqual(qos, position_qos_)) {
    src_route_position_.reset();
    position_sub_.reset();
    // Record the topic even when it is empty, so that entering the previous
    // topic again is seen as a change and resubscribes.
    position_topic_ = topic;
    position_qos_ = qos;

    if (!topic.empty()) {
      Subscribe<marti_nav_msgs::msg::RoutePosition>(
        position_topic_, qos, position_sub_,
        [this](marti_nav_msgs::msg::RoutePosition::ConstSharedPtr msg) {
          handleRoutePosition(msg);
        });

      RCLCPP_INFO(Logger(), "Subscribing to %s", position_topic_.c_str());
    }
  }
}

void RoutePlugin::handleRoutePosition(
  const marti_nav_msgs::msg::RoutePosition::ConstSharedPtr position)
{
  src_route_position_ = position;
}

void RoutePlugin::handleRoute(const marti_nav_msgs::msg::Route::ConstSharedPtr route)
{
  src_route_ = sru::Route(*route);
}

void RoutePlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message, 1.0);
}

void RoutePlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message, 1.0);
}

void RoutePlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message, 1.0);
}

QWidget * RoutePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool RoutePlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  DrawIcon();

  initialized_ = true;
  return true;
}

void RoutePlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  if (!src_route_.valid()) {
    PrintError("No valid route received");
    return;
  }

  sru::Route route = src_route_;
  if (route.header.frame_id.empty()) {
    route.header.frame_id = "wgs84";
  }

  stu::Transform transform;
  if (!GetTransform(route.header.frame_id, rclcpp::Time(), transform)) {
    PrintError("Failed to transform route");
    return;
  }

  sru::transform(route, transform, target_frame_);
  sru::projectToXY(route);
  sru::fillOrientations(route);

  DrawRoute(route);

  bool ok = true;
  if (route.valid() && src_route_position_) {
    sru::RoutePoint point;
    if (sru::interpolateRoutePosition(point, route, *src_route_position_, true)) {
      DrawRoutePoint(point);
    } else {
      PrintError("Failed to find route position in route");
      ok = false;
    }
  }

  if (ok) {
    PrintInfo("OK");
  }
}

void RoutePlugin::DrawStopWaypoint(double x, double y)
{
  const double a = 2;
  const double S = a * 2.414213562373095;

  glBegin(GL_POLYGON);

  glColor3f(1.0, 0.0, 0.0);

  glVertex2d(x + S / 2.0, y - a / 2.0);
  glVertex2d(x + S / 2.0, y + a / 2.0);
  glVertex2d(x + a / 2.0, y + S / 2.0);
  glVertex2d(x - a / 2.0, y + S / 2.0);
  glVertex2d(x - S / 2.0, y + a / 2.0);
  glVertex2d(x - S / 2.0, y - a / 2.0);
  glVertex2d(x - a / 2.0, y - S / 2.0);
  glVertex2d(x + a / 2.0, y - S / 2.0);

  glEnd();
}

void RoutePlugin::DrawRoute(const sru::Route & route)
{
  const QColor color = ui_.color->color();
  glColor4d(color.redF(), color.greenF(), color.blueF(), 1.0);

  if (draw_style_ == LINES) {
    glLineWidth(DevicePixels(3));
    glBegin(GL_LINE_STRIP);
  } else {
    glPointSize(DevicePixels(2));
    glBegin(GL_POINTS);
  }

  for (const auto & point : route.points) {
    glVertex2d(
      point.position().x(),
      point.position().y());
  }
  glEnd();
}

void RoutePlugin::DrawRoutePoint(const sru::RoutePoint & point)
{
  const double arrow_size = ui_.iconsize->value();

  tf2::Vector3 v1(arrow_size, 0.0, 0.0);
  tf2::Vector3 v2(0.0, arrow_size / 2.0, 0.0);
  tf2::Vector3 v3(0.0, -arrow_size / 2.0, 0.0);

  tf2::Transform point_g(point.orientation(), point.position());

  v1 = point_g * v1;
  v2 = point_g * v2;
  v3 = point_g * v3;

  const QColor color = ui_.positioncolor->color();
  glLineWidth(DevicePixels(3));
  glBegin(GL_POLYGON);
  glColor4d(color.redF(), color.greenF(), color.blueF(), 1.0);
  glVertex2d(v1.x(), v1.y());
  glVertex2d(v2.x(), v2.y());
  glVertex2d(v3.x(), v3.y());
  glEnd();
}

void RoutePlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos, "route");
  rmw_qos_profile_t position_qos = position_qos_;
  LoadQosConfig(node, position_qos, "position");
  if (const auto route_topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(route_topic->c_str());
  }
  if (const auto color = ReadSetting<std::string>(node, "color")) {
    ui_.color->setColor(QColor(color->c_str()));
  }
  if (const auto pos_topic = ReadSetting<std::string>(node, "postopic")) {
    ui_.positiontopic->setText(pos_topic->c_str());
  }
  if (const auto poscolor = ReadSetting<std::string>(node, "poscolor")) {
    ui_.positioncolor->setColor(QColor(poscolor->c_str()));
  }
  if (const auto icon_size = ReadSetting<int>(node, "icon_size")) {
    ui_.iconsize->setValue(*icon_size);
  }

  if (const auto draw_style = ReadSetting<std::string>(node, "draw_style")) {
    if (*draw_style == "lines") {
      draw_style_ = LINES;
      ui_.drawstyle->setCurrentIndex(0);
    } else if (*draw_style == "points") {
      draw_style_ = POINTS;
      ui_.drawstyle->setCurrentIndex(1);
    }
  }

  connectRouteCallback(ui_.topic->text().trimmed().toStdString(), qos);
  connectPositionCallback(ui_.positiontopic->text().trimmed().toStdString(), position_qos);
}

void RoutePlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  std::string route_topic = ui_.topic->text().toStdString();
  emitter << YAML::Key << "topic" << YAML::Value << route_topic;

  std::string color = ui_.color->color().name().toStdString();
  emitter << YAML::Key << "color" << YAML::Value << color;

  std::string pos_topic = ui_.positiontopic->text().toStdString();
  emitter << YAML::Key << "postopic" << YAML::Value << pos_topic;

  std::string pos_color = ui_.positioncolor->color().name().toStdString();
  emitter << YAML::Key << "poscolor" << YAML::Value << pos_color;

  emitter << YAML::Key << "icon_size" << YAML::Value << ui_.iconsize->value();

  std::string draw_style = ui_.drawstyle->currentText().toStdString();
  emitter << YAML::Key << "draw_style" << YAML::Value << draw_style;

  SaveQosConfig(emitter, qos_, "route");
  SaveQosConfig(emitter, position_qos_, "position");
}
}   // namespace mapviz_plugins
