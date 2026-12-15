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

#include <mapviz_plugins/path_plugin.hpp>

// QT libraries
#include <QColor>
#include <QLineEdit>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QString>
#include <QWidget>

// C++ standard libraries
#include <functional>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/default_colors.hpp>
#include <mapviz_plugins/point_drawing_plugin.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "yaml-cpp/yaml.h"

// ROS libraries
#include <rclcpp/rclcpp.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::PathPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
PathPlugin::PathPlugin()
: PointDrawingPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  has_message_(false)
{
  ui_.setupUi(config_widget_);
  ui_.path_color->setColor(DefaultDrawColor());

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
  connect(
    ui_.path_color, SIGNAL(colorEdited(const QColor&)), this,
    SLOT(SetColor(const QColor&)));
  QObject::connect(
    ui_.buttonResetBuffer, SIGNAL(pressed()), this,
    SLOT(ClearPoints()));
}

void PathPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "nav_msgs/msg/Path",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void PathPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void PathPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    ClearPoints();
    has_message_ = false;
    PrintWarning("No messages received");

    path_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    if (!topic.empty()) {
      // Subscribe() delivers each message to handlePath() on the GUI
      // thread, where plugin state may be touched without locking.
      Subscribe<nav_msgs::msg::Path>(
        topic_, qos, path_sub_,
        [this](nav_msgs::msg::Path::ConstSharedPtr msg) {handlePath(msg);});
      RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
    }
  }
}

void PathPlugin::handlePath(const nav_msgs::msg::Path::ConstSharedPtr path)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  ClearPoints();

  std::string frame_id = path->header.frame_id;
  if (frame_id.size() > MAX_FRAME_ID_LENGTH) {
    PrintWarning(
      "The path's frame ID is " + std::to_string(frame_id.size()) +
      " characters long; using its first " + std::to_string(MAX_FRAME_ID_LENGTH));
    frame_id.resize(MAX_FRAME_ID_LENGTH);
  }

  for (unsigned int i = 0; i < path->poses.size(); i++) {
    StampedPoint stamped_point;
    stamped_point.stamp = MessageTime(path->header.stamp);
    stamped_point.source_frame = frame_id;
    stamped_point.point = tf2::Vector3(
      path->poses[i].pose.position.x,
      path->poses[i].pose.position.y, 0);

    pushPoint(stamped_point);
  }
}

void PathPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void PathPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void PathPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * PathPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool PathPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();
  // The icon is drawn in the base class's color, which otherwise only follows
  // the color button once the user edits it.
  SetColor(ui_.path_color->color());
  DrawIcon();
  return true;
}

void PathPlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  // The path is drawn as lines, with its points marked in a darker color.
  const QColor color = ui_.path_color->color();
  const bool lines = DrawPointsAs(scale, LINES, color);
  const bool points = DrawPointsAs(scale, POINTS, color.darker(200));
  if (lines && points) {
    PrintInfo("OK");
  }
}

void PathPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (node["topic"]) {
    std::string topic = node["topic"].as<std::string>();
    ui_.topic->setText(topic.c_str());
  }
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);

  if (node["color"]) {
    std::string color = node["color"].as<std::string>();
    QColor qcolor(color.c_str());
    SetColor(qcolor);
    ui_.path_color->setColor(qcolor);
  }
}

void PathPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  std::string topic = ui_.topic->text().toStdString();
  emitter << YAML::Key << "topic" << YAML::Value << topic;

  std::string color = ui_.path_color->color().name().toStdString();
  emitter << YAML::Key << "color" << YAML::Value << color;

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
