// *****************************************************************************
//
// Copyright (c) 2013, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/gps_plugin.hpp>

// QT libraries
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <QWidget>

// C++ standard libraries
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/default_colors.hpp>
#include <mapviz_plugins/has_position.hpp>
#include <mapviz_plugins/point_drawing_plugin.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <mapviz_plugins/topic_type_watcher.hpp>
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "yaml-cpp/yaml.h"

// ROS libraries
#include <rclcpp/rclcpp.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::GpsPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
namespace
{
constexpr std::string_view kGpsFixType = "gps_msgs/msg/GPSFix";
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
constexpr std::string_view kGnssFixType = "gps_msgs/msg/GNSSFix";
#endif
}  // namespace

GpsPlugin::GpsPlugin()
: PointDrawingPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  type_watcher_(SupportedTypes()),
  has_message_(false)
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
    ui_.positiontolerance, SIGNAL(valueChanged(double)), this,
    SLOT(PositionToleranceChanged(double)));
  QObject::connect(
    ui_.buffersize, SIGNAL(valueChanged(int)), this,
    SLOT(BufferSizeChanged(int)));
  QObject::connect(
    ui_.drawstyle, SIGNAL(textActivated(QString)), this,
    SLOT(SetDrawStyle(QString)));
  QObject::connect(
    ui_.static_arrow_sizes, SIGNAL(clicked(bool)),
    this, SLOT(SetStaticArrowSizes(bool)));
  QObject::connect(
    ui_.arrow_size, SIGNAL(valueChanged(int)),
    this, SLOT(SetArrowSize(int)));
  QObject::connect(
    ui_.color, SIGNAL(colorEdited(const QColor&)), this,
    SLOT(SetColor(const QColor&)));
  QObject::connect(
    ui_.show_laps, SIGNAL(toggled(bool)), this,
    SLOT(LapToggled(bool)));
  QObject::connect(
    ui_.buttonResetBuffer, SIGNAL(pressed()), this,
    SLOT(ClearPoints()));
}

std::vector<std::string> GpsPlugin::SupportedTypes()
{
  return {
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
    std::string(kGnssFixType),
#endif
    std::string(kGpsFixType)};
}

void GpsPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    SupportedTypes(),
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void GpsPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void GpsPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_) ) {
    initialized_ = false;
    ClearPoints();
    has_message_ = false;
    PrintWarning("No messages received");

    gps_sub_.reset();
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
    gnss_sub_.reset();
#endif

    topic_ = topic;
    qos_ = qos;
    // Subscribing to one topic under several types fails on some middleware,
    // so subscribe with the one type the topic is published with.
    type_watcher_.Watch(
      topic_, TopicSource(),
      [this](const std::string & type) {SubscribeWithType(type);});
  }
}

void GpsPlugin::SubscribeWithType(const std::string & type)
{
  // Subscribe() delivers each message on the GUI thread, where plugin state
  // may be touched without locking.
  if (type == kGpsFixType) {
    Subscribe<gps_msgs::msg::GPSFix>(
      topic_, qos_, gps_sub_,
      [this](gps_msgs::msg::GPSFix::ConstSharedPtr msg) {handleGpsFix(msg);});
  }
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
  if (type == kGnssFixType) {
    Subscribe<gps_msgs::msg::GNSSFix>(
      topic_, qos_, gnss_sub_,
      [this](gps_msgs::msg::GNSSFix::ConstSharedPtr msg) {handleGnssFix(msg);});
  }
#endif

  RCLCPP_INFO(Logger(), "Subscribing to %s (%s)", topic_.c_str(), type.c_str());
}

void GpsPlugin::handleGpsFix(const gps_msgs::msg::GPSFix::ConstSharedPtr gps)
{
  // The track is in degrees clockwise from north.
  AddFix(*gps, M_PI_2 - gps->track * (M_PI / 180.0));
}

#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
void GpsPlugin::handleGnssFix(const gps_msgs::msg::GNSSFix::ConstSharedPtr gnss)
{
  // Unlike the track of a GPSFix, the course is in radians.
  AddFix(*gnss, M_PI_2 - gnss->course_over_ground);
}
#endif

template<typename FixT>
void GpsPlugin::AddFix(const FixT & fix, double yaw)
{
  last_fix_usable_ = false;
  if (!tf_manager_->LocalXyUtil()->Initialized()) {
    PrintError("No origin initialized; dropping messages");
    return;
  }
  // Without a position there is nothing to draw, and 0,0 or NaN would pull
  // the track off to the other side of the world.
  if (!HasPosition(fix)) {
    PrintWarning("The last fix has no position");
    return;
  }
  last_fix_usable_ = true;
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  StampedPoint stamped_point;
  stamped_point.stamp = MessageTime(fix.header.stamp);
  stamped_point.source_frame = tf_manager_->LocalXyUtil()->Frame();
  double x;
  double y;
  tf_manager_->LocalXyUtil()->ToLocalXy(fix.latitude, fix.longitude, x, y);

  stamped_point.point = tf2::Vector3(x, y, DrawnAltitude(fix));

  // A fix without a track or course has no heading, so it gets none rather
  // than a NaN orientation.
  auto temp_quat = tf2::Quaternion::getIdentity();
  if (std::isfinite(yaw)) {
    temp_quat.setRPY(0, 0, yaw);
  }
  stamped_point.orientation = temp_quat;

  pushPoint(std::move(stamped_point) );
}

void GpsPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void GpsPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void GpsPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * GpsPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool GpsPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();
  SetColor(ui_.color->color());

  return true;
}

void GpsPlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  if (DrawPoints(scale) && last_fix_usable_) {
    PrintInfo("OK");
  }
}

void GpsPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (const auto topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(topic->c_str());
  }

  if (const auto color = ReadSetting<std::string>(node, "color")) {
    QColor qcolor(color->c_str());
    SetColor(qcolor);
    ui_.color->setColor(qcolor);
  }

  if (const auto draw_style = ReadSetting<std::string>(node, "draw_style")) {
    if (*draw_style == "lines") {
      ui_.drawstyle->setCurrentIndex(0);
      SetDrawStyle(LINES);
    } else if (*draw_style == "points") {
      ui_.drawstyle->setCurrentIndex(1);
      SetDrawStyle(POINTS);
    } else if (*draw_style == "arrows") {
      ui_.drawstyle->setCurrentIndex(2);
      SetDrawStyle(ARROWS);
    }
  }

  if (const auto position_tolerance = ReadSetting<double>(node, "position_tolerance")) {
    ui_.positiontolerance->setValue(*position_tolerance);
    PositionToleranceChanged(*position_tolerance);
  }

  if (const auto value = ReadSetting<int>(node, "buffer_size")) {
    // The widget clamps the value to its range; use what it holds.
    ui_.buffersize->setValue(*value);
    BufferSizeChanged(ui_.buffersize->value());
  }

  if (const auto show_laps = ReadSetting<bool>(node, "show_laps")) {
    ui_.show_laps->setChecked(*show_laps);
    LapToggled(*show_laps);
  }

  if (const auto static_arrow_sizes = ReadSetting<bool>(node, "static_arrow_sizes")) {
    ui_.static_arrow_sizes->setChecked(*static_arrow_sizes);
    SetStaticArrowSizes(*static_arrow_sizes);
  }

  if (const auto arrow_size = ReadSetting<int>(node, "arrow_size")) {
    ui_.arrow_size->setValue(*arrow_size);
    SetArrowSize(*arrow_size);
  }

  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);
}

void GpsPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  std::string topic = ui_.topic->text().toStdString();
  emitter << YAML::Key << "topic" << YAML::Value << topic;

  emitter << YAML::Key << "color" << YAML::Value
          << ui_.color->color().name().toStdString();

  std::string draw_style = ui_.drawstyle->currentText().toStdString();
  emitter << YAML::Key << "draw_style" << YAML::Value << draw_style;

  emitter << YAML::Key << "position_tolerance" <<
    YAML::Value << positionTolerance();

  emitter << YAML::Key << "buffer_size" << YAML::Value << bufferSize();

  bool show_laps = ui_.show_laps->isChecked();
  emitter << YAML::Key << "show_laps" << YAML::Value << show_laps;

  emitter << YAML::Key
          << "static_arrow_sizes"
          << YAML::Value
          << ui_.static_arrow_sizes->isChecked();

  emitter << YAML::Key << "arrow_size" << YAML::Value << ui_.arrow_size->value();

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
