// *****************************************************************************
//
// Copyright (c) 2014-2020, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/tf_frame_plugin.hpp>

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
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/select_frame_dialog.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/default_colors.hpp>
#include <mapviz_plugins/point_drawing_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer_interface.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::TfFramePlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
TfFramePlugin::TfFramePlugin()
: PointDrawingPlugin()
  , ui_()
  , config_widget_(new QWidget())
{
  ui_.setupUi(config_widget_);

  ui_.color->setColor(DefaultDrawColor());

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(
    ui_.selectframe, SIGNAL(clicked()), this,
    SLOT(SelectFrame()));
  QObject::connect(
    ui_.frame, SIGNAL(editingFinished()), this,
    SLOT(FrameEdited()));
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
    ui_.buttonResetBuffer, SIGNAL(pressed()), this,
    SLOT(ClearPoints()));
}

void TfFramePlugin::SelectFrame()
{
  std::string frame = mapviz::SelectFrameDialog::selectFrame(tf_buf_);
  if (!frame.empty()) {
    ui_.frame->setText(QString::fromStdString(frame));
    FrameEdited();
  }
}

void TfFramePlugin::FrameEdited()
{
  source_frame_ = ui_.frame->text().toStdString();
  has_transform_ = false;
  PrintWarning("Waiting for transform");

  RCLCPP_INFO(Logger(), "Setting target frame to to %s", source_frame_.c_str());

  initialized_ = true;
}

void TfFramePlugin::TimerCallback()
{
  if (!initialized_) {
    return;
  }

  swri_transform_util::Transform transform;
  has_transform_ = GetTransform(Clock()->now(), transform);
  if (has_transform_) {
    StampedPoint stamped_point;
    stamped_point.point = transform.GetOrigin();
    stamped_point.orientation = transform.GetOrientation();
    stamped_point.source_frame = target_frame_;
    stamped_point.stamp = MessageTime(tf2_ros::toMsg(transform.GetStamp()));
    stamped_point.transformed = false;

    pushPoint(stamped_point);
  } else {
    PrintError("No transform between " + source_frame_ + " and " + target_frame_);
  }
}

void TfFramePlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void TfFramePlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void TfFramePlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * TfFramePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool TfFramePlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  // A QTimer (instead of a ROS wall timer) so TimerCallback() runs on the
  // GUI thread, which owns the plugin's state and the TransformManager.
  QObject::connect(
    &timer_, &QTimer::timeout,
    this, &TfFramePlugin::TimerCallback);
  timer_.start(100);

  SetColor(ui_.color->color());

  return true;
}

void TfFramePlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  // The points already drawn stay when the frame's transform is lost.
  if (DrawPoints(scale) && has_transform_) {
    PrintInfo("OK");
  }
}
void TfFramePlugin::LoadConfig(
  const YAML::Node & node,
  const std::string & /*path*/)
{
  if (const auto value = ReadSetting<std::string>(node, "frame")) {
    source_frame_ = *value;
    ui_.frame->setText(source_frame_.c_str());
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

  if (const auto static_arrow_sizes = ReadSetting<bool>(node, "static_arrow_sizes")) {
    ui_.static_arrow_sizes->setChecked(*static_arrow_sizes);
    SetStaticArrowSizes(*static_arrow_sizes);
  }

  if (const auto arrow_size = ReadSetting<int>(node, "arrow_size")) {
    ui_.arrow_size->setValue(*arrow_size);
    SetArrowSize(*arrow_size);
  }

  FrameEdited();
}

void TfFramePlugin::SaveConfig(
  YAML::Emitter & emitter,
  const std::string & /*path*/)
{
  emitter << YAML::Key << "frame" << YAML::Value
          << ui_.frame->text().toStdString();
  emitter << YAML::Key << "color" << YAML::Value
          << ui_.color->color().name().toStdString();

  std::string draw_style = ui_.drawstyle->currentText().toStdString();
  emitter << YAML::Key << "draw_style" << YAML::Value << draw_style;

  emitter << YAML::Key << "position_tolerance" <<
    YAML::Value << positionTolerance();

  emitter << YAML::Key << "buffer_size" << YAML::Value << bufferSize();

  emitter << YAML::Key
          << "static_arrow_sizes"
          << YAML::Value
          << ui_.static_arrow_sizes->isChecked();

  emitter << YAML::Key << "arrow_size" << YAML::Value << ui_.arrow_size->value();
}
}   // namespace mapviz_plugins
