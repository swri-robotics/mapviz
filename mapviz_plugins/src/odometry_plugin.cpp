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

#include <mapviz_plugins/odometry_plugin.hpp>

// QT libraries
#include <QBrush>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QLineEdit>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QPushButton>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <QTransform>
#include <QWidget>

// C++ standard libraries
#include <algorithm>
#include <array>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <mapviz_plugins/default_colors.hpp>
#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/point_drawing_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::OdometryPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
OdometryPlugin::OdometryPlugin()
: PointDrawingPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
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
    ui_.show_covariance, SIGNAL(toggled(bool)), this,
    SLOT(CovariancedToggled(bool)));
  QObject::connect(
    ui_.show_all_covariances, SIGNAL(toggled(bool)), this,
    SLOT(ShowAllCovariancesToggled(bool)));
  QObject::connect(
    ui_.buttonResetBuffer, SIGNAL(pressed()), this,
    SLOT(ClearPoints()));
}

void OdometryPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "nav_msgs/msg/Odometry",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void OdometryPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void OdometryPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    ClearPoints();
    has_message_ = false;
    PrintWarning("No messages received");

    odometry_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    if (!topic.empty()) {
      // Subscribe() delivers each message to handleOdometry() on the GUI
      // thread, so plugin state may be touched there without locking.
      Subscribe<nav_msgs::msg::Odometry>(
        topic_, qos, odometry_sub_,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr odometry) {
          handleOdometry(odometry);
        });

      RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
    }
  }
}

void OdometryPlugin::handleOdometry(
  const nav_msgs::msg::Odometry::ConstSharedPtr odometry)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // Note that unlike some plugins, this one does not store nor rely on the
  // source_frame_ member variable.  This one can potentially store many
  // messages with different source frames, so we need to store and transform
  // them individually.
  StampedPoint stamped_point;
  stamped_point.stamp = MessageTime(odometry->header.stamp);
  stamped_point.source_frame = odometry->header.frame_id;

  stamped_point.point = tf2::Vector3(
    odometry->pose.pose.position.x,
    odometry->pose.pose.position.y,
    odometry->pose.pose.position.z);

  stamped_point.orientation = tf2::Quaternion(
    odometry->pose.pose.orientation.x,
    odometry->pose.pose.orientation.y,
    odometry->pose.pose.orientation.z,
    odometry->pose.pose.orientation.w);

  // Row by row: xx, xy, yx and yy, of a 6 by 6 matrix.
  const auto & covariance = odometry->pose.covariance;
  stamped_point.covariance = {covariance[0], covariance[1], covariance[6], covariance[7]};

  pushPoint(std::move(stamped_point));
}

void OdometryPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void OdometryPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void OdometryPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * OdometryPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool OdometryPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();
  SetColor(ui_.color->color());

  return true;
}

void OdometryPlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  if (ui_.show_covariance->isChecked()) {
    DrawCovariance();
  }
  if (DrawPoints(scale)) {
    PrintInfo("OK");
  }
}

void OdometryPlugin::Paint(QPainter * painter, double /*x*/, double /*y*/, double /*scale*/)
{
  // dont render any timestamps if the show_timestamps is set to 0
  const int interval = ui_.show_timestamps->value();
  if (interval == 0) {
    return;
  }

  QTransform tf = painter->worldTransform();
  QFont font("Helvetica", 10);
  painter->setFont(font);
  painter->save();
  painter->resetTransform();

  // set the draw color for the text to be the same as the rest
  QPen pen(QBrush(ui_.color->color()), 1);
  painter->setPen(pen);

  int counter = 0;    // used to alternate between rendering text on some points
  for (const StampedPoint & point : points()) {
    // this renders a timestamp every 'interval' points
    if (point.transformed && counter % interval == 0) {
      QPointF qpoint = tf.map(
        QPointF(
          point.transformed_point.getX(),
          point.transformed_point.getY()));
      QString time;
      time.setNum(point.stamp.seconds(), 'g', 12);
      painter->drawText(qpoint, time);
    }
    counter++;
  }

  painter->restore();
}

void OdometryPlugin::LoadConfig(
  const YAML::Node & node,
  const std::string & /*path*/)
{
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

  if (const auto buffer_size = ReadSetting<int>(node, "buffer_size")) {
    ui_.buffersize->setValue(*buffer_size);
    BufferSizeChanged(*buffer_size);
  }
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);

  if (const auto show_covariance = ReadSetting<bool>(node, "show_covariance")) {
    ui_.show_covariance->setChecked(*show_covariance);
    CovariancedToggled(*show_covariance);
  }

  if (const auto show_all_covariances = ReadSetting<bool>(node, "show_all_covariances")) {
    ui_.show_all_covariances->setChecked(*show_all_covariances);
    ShowAllCovariancesToggled(*show_all_covariances);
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

  // A number of points, but older configs may have decimals, which were
  // rounded down.
  if (const auto value = ReadSetting<double>(node, "show_timestamps")) {
    const double max = ui_.show_timestamps->maximum();
    ui_.show_timestamps->setValue(*value > 0.0 ? static_cast<int>(std::min(*value, max)) : 0);
  }

  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);
}

void OdometryPlugin::SaveConfig(
  YAML::Emitter & emitter,
  const std::string & /*path*/)
{
  std::string topic = ui_.topic->text().toStdString();
  emitter << YAML::Key << "topic" << YAML::Value << topic;

  std::string color = ui_.color->color().name().toStdString();
  emitter << YAML::Key << "color" << YAML::Value << color;

  std::string draw_style = ui_.drawstyle->currentText().toStdString();
  emitter << YAML::Key << "draw_style" << YAML::Value << draw_style;

  emitter << YAML::Key << "position_tolerance" <<
    YAML::Value << positionTolerance();

  emitter << YAML::Key << "buffer_size" << YAML::Value << bufferSize();

  bool show_laps = ui_.show_laps->isChecked();
  emitter << YAML::Key << "show_laps" << YAML::Value << show_laps;

  bool show_covariance = ui_.show_covariance->isChecked();
  emitter << YAML::Key << "show_covariance" << YAML::Value << show_covariance;

  bool show_all_covariances = ui_.show_all_covariances->isChecked();
  emitter << YAML::Key << "show_all_covariances" << YAML::Value << show_all_covariances;

  emitter << YAML::Key
          << "static_arrow_sizes"
          << YAML::Value
          << ui_.static_arrow_sizes->isChecked();

  emitter << YAML::Key << "arrow_size" << YAML::Value << ui_.arrow_size->value();

  emitter << YAML::Key << "show_timestamps" << YAML::Value << ui_.show_timestamps->value();

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
