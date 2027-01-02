// *****************************************************************************
//
// Copyright (c) 2015, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/laserscan_plugin.hpp>

// QT libraries
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <QVariant>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <mapviz/color_button.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::LaserScanPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
LaserScanPlugin::LaserScanPlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  alpha_(1.0),
  min_value_(0.0),
  max_value_(100.0),
  point_size_(3),
  buffer_size_(1),
  has_message_(false),
  prev_ranges_size_(0),
  prev_angle_min_(0.0),
  prev_increment_(0.0)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  // Initialize color selector colors
  ui_.min_color->setColor(Qt::white);
  ui_.max_color->setColor(Qt::black);

  // Set color transformer choices
  ui_.color_transformer->addItem(QString("Flat Color"), QVariant(0));
  ui_.color_transformer->addItem(QString("Intensity"), QVariant(1));
  ui_.color_transformer->addItem(QString("Range"), QVariant(2));
  ui_.color_transformer->addItem(QString("X Axis"), QVariant(3));
  ui_.color_transformer->addItem(QString("Y Axis"), QVariant(4));
  ui_.color_transformer->addItem(QString("Z Axis"), QVariant(5));

  QObject::connect(
    ui_.selecttopic,
    SIGNAL(clicked()),
    this,
    SLOT(SelectTopic()));
  QObject::connect(
    ui_.topic,
    SIGNAL(editingFinished()),
    this,
    SLOT(TopicEdited()));
  QObject::connect(
    ui_.alpha,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(AlphaEdited(double)));
  QObject::connect(
    ui_.color_transformer,
    SIGNAL(currentIndexChanged(int)),
    this,
    SLOT(ColorTransformerChanged(int)));
  QObject::connect(
    ui_.max_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(UpdateColors()));
  QObject::connect(
    ui_.min_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(UpdateColors()));
  QObject::connect(
    ui_.minValue,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(MinValueChanged(double)));
  QObject::connect(
    ui_.maxValue,
    SIGNAL(valueChanged(double)),
    this,
    SLOT(MaxValueChanged(double)));
  QObject::connect(
    ui_.bufferSize,
    SIGNAL(valueChanged(int)),
    this,
    SLOT(BufferSizeChanged(int)));
  QObject::connect(
    ui_.pointSize,
    SIGNAL(valueChanged(int)),
    this,
    SLOT(PointSizeChanged(int)));
  QObject::connect(
    ui_.use_rainbow,
    SIGNAL(stateChanged(int)),
    this,
    SLOT(UseRainbowChanged(int)));

  QObject::connect(
    ui_.max_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(DrawIcon()));
  QObject::connect(
    ui_.min_color,
    SIGNAL(colorEdited(const QColor&)),
    this,
    SLOT(DrawIcon()));
  QObject::connect(
    this,
    SIGNAL(TargetFrameChanged(const std::string&)),
    this,
    SLOT(ResetTransformedScans()));
  QObject::connect(
    ui_.buttonResetBuffer,
    SIGNAL(clicked()),
    this,
    SLOT(ClearHistory()));
}

void LaserScanPlugin::ClearHistory()
{
  RCLCPP_DEBUG(Logger(), "LaserScan::ClearHistory()");
  scans_.clear();
}

void LaserScanPlugin::DrawIcon()
{
  if (icon_) {
    QPixmap icon = mapviz::IconWidget::CreatePixmap();

    QPainter painter(&icon);
    painter.setRenderHint(QPainter::Antialiasing, true);

    QPen pen;
    pen.setWidth(4);
    pen.setCapStyle(Qt::RoundCap);

    pen.setColor(ui_.min_color->color());
    painter.setPen(pen);
    painter.drawPoint(2, 13);

    pen.setColor(ui_.min_color->color());
    painter.setPen(pen);
    painter.drawPoint(4, 6);

    pen.setColor(ui_.max_color->color());
    painter.setPen(pen);
    painter.drawPoint(12, 9);

    pen.setColor(ui_.max_color->color());
    painter.setPen(pen);
    painter.drawPoint(13, 2);

    icon_->SetPixmap(icon);
  }
}

void LaserScanPlugin::ResetTransformedScans()
{
  for (Scan & scan : scans_) {
    scan.transformed = false;
  }
}

QColor LaserScanPlugin::CalculateColor(
  const StampedPoint & point,
  bool has_intensity)
{
  double val;
  int color_transformer = ui_.color_transformer->currentIndex();
  if (color_transformer == COLOR_RANGE) {
    val = point.range;
  } else if (color_transformer == COLOR_INTENSITY && has_intensity) {
    val = point.intensity;
  } else if (color_transformer == COLOR_X) {
    val = point.point.x();
  } else if (color_transformer == COLOR_Y) {
    val = point.point.y();
  } else if (color_transformer == COLOR_Z) {
    val = point.transformed_point.z();
  } else {
    // No intensity or  (color_transformer == COLOR_FLAT)
    return ui_.min_color->color();
  }
  if (max_value_ > min_value_) {
    val = (val - min_value_) / (max_value_ - min_value_);
  }
  val = std::max(0.0, std::min(val, 1.0));
  if (ui_.use_rainbow->isChecked()) {
    // Hue Interpolation
    int hue = static_cast<int>(val * 255);
    return QColor::fromHsl(hue, 255, 127, 255);
  } else {
    const QColor min_color = ui_.min_color->color();
    const QColor max_color = ui_.max_color->color();
    // RGB Interpolation
    int red, green, blue;
    red = static_cast<int>(val * max_color.red() + ((1.0 - val) * min_color.red()));
    green = static_cast<int>(val * max_color.green() + ((1.0 - val) * min_color.green()));
    blue = static_cast<int>(val * max_color.blue() + ((1.0 - val) * min_color.blue()));
    return QColor(red, green, blue, 255);
  }
}

void LaserScanPlugin::UpdateColors()
{
  for (auto & scan : scans_) {
    for (auto & point : scan.points) {
      point.color = CalculateColor(point, scan.has_intensity);
    }
  }
}

void LaserScanPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "sensor_msgs/msg/LaserScan",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void LaserScanPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void LaserScanPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    scans_.clear();
    has_message_ = false;
    PrintWarning("No messages received");

    laserscan_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    if (!topic.empty()) {
      // Subscribe() delivers each message to handleLaserScan() on the GUI
      // thread, where plugin state may be touched without locking.
      Subscribe<sensor_msgs::msg::LaserScan>(
        topic_, qos, laserscan_sub_,
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {handleLaserScan(msg);});

      RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
    }
  }
}

void LaserScanPlugin::MinValueChanged(double value)
{
  min_value_ = value;
  UpdateColors();
}

void LaserScanPlugin::MaxValueChanged(double value)
{
  max_value_ = value;
  UpdateColors();
}

void LaserScanPlugin::BufferSizeChanged(int value)
{
  buffer_size_ = static_cast<size_t>(value);

  if (buffer_size_ > 0) {
    while (scans_.size() > buffer_size_) {
      scans_.pop_front();
    }
  }
}

void LaserScanPlugin::PointSizeChanged(int value)
{
  point_size_ = static_cast<size_t>(value);
}

void LaserScanPlugin::updatePreComputedTriginometic(
  const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (msg->ranges.size() != prev_ranges_size_ ||
    msg->angle_min != prev_angle_min_ ||
    msg->angle_increment != prev_increment_)
  {
    prev_ranges_size_ = msg->ranges.size();
    prev_angle_min_ = msg->angle_min;
    prev_increment_ = msg->angle_increment;

    precomputed_cos_.resize(msg->ranges.size() );
    precomputed_sin_.resize(msg->ranges.size() );

    for (size_t i = 0; i < msg->ranges.size(); i++) {
      double angle = msg->angle_min + msg->angle_increment * i;
      precomputed_cos_[i] = cos(angle);
      precomputed_sin_[i] = sin(angle);
    }
  }
}

bool LaserScanPlugin::GetScanTransform(
  const Scan & scan,
  swri_transform_util::Transform & transform)
{
  bool was_using_latest_transforms = this->use_latest_transforms_;
  // Try first with use_latest_transforms_ = false
  this->use_latest_transforms_ = false;
  bool has_tranform = GetTransform(scan.source_frame_, scan.stamp, transform);
  if (!has_tranform && was_using_latest_transforms) {
    // If failed use_latest_transforms_ = true
    this->use_latest_transforms_ = true;
    has_tranform = GetTransform(scan.source_frame_, scan.stamp, transform);
  }

  this->use_latest_transforms_ = was_using_latest_transforms;
  return has_tranform;
}

void LaserScanPlugin::handleLaserScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // Note that unlike some plugins, this one does not store nor rely on the
  // source_frame_ member variable.  This one can potentially store many
  // messages with different source frames, so we need to store and transform
  // them individually.

  Scan scan;
  scan.stamp = MessageTime(msg->header.stamp);
  scan.color = QColor::fromRgbF(1.0f, 0.0f, 0.0f, 1.0f);
  scan.source_frame_ = msg->header.frame_id;
  scan.has_intensity = !msg->intensities.empty();
  scan.points.reserve(msg->ranges.size() );

  double x, y;
  updatePreComputedTriginometic(msg);

  swri_transform_util::Transform transform;
  scan.transformed = GetScanTransform(scan, transform);

  for (size_t i = 0; i < msg->ranges.size(); i++) {
    // Discard the point if it's out of range.  REP 117 reports no return as
    // infinity and an invalid measurement as NaN; neither is a point, even
    // when the scan's limits are infinite.
    if (!std::isfinite(msg->ranges[i]) ||
      msg->ranges[i] < msg->range_min || msg->ranges[i] > msg->range_max)
    {
      continue;
    }
    StampedPoint point;
    x = precomputed_cos_[i] * msg->ranges[i];
    y = precomputed_sin_[i] * msg->ranges[i];
    point.point = tf2::Vector3(x, y, 0.0f);
    point.range = msg->ranges[i];
    if (i < msg->intensities.size()) {
      point.intensity = msg->intensities[i];
    }

    if (scan.transformed) {
      point.transformed_point = transform * point.point;
    }
    point.color = CalculateColor(point, scan.has_intensity);
    scan.points.push_back(point);
  }
  scans_.push_back(scan);

  // If there are more items in the scan buffer than buffer_size_, remove them
  if (buffer_size_ > 0) {
    while (scans_.size() > buffer_size_) {
      scans_.pop_front();
    }
  }
}

void LaserScanPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void LaserScanPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void LaserScanPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * LaserScanPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool LaserScanPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  DrawIcon();

  return true;
}

void LaserScanPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  glPointSize(DevicePixels(point_size_));
  glBegin(GL_POINTS);

  std::deque<Scan>::const_iterator scan_it = scans_.begin();
  while (scan_it != scans_.end()) {
    if (scan_it->transformed) {
      for (const auto & point : scan_it->points) {
        glColor4d(
          point.color.redF(),
          point.color.greenF(),
          point.color.blueF(),
          alpha_);
        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
      }
    }
    ++scan_it;
  }

  glEnd();
}

void LaserScanPlugin::UseRainbowChanged(int check_state)
{
  if (check_state == Qt::Checked) {
    ui_.max_color->setVisible(false);
    ui_.min_color->setVisible(false);
    ui_.maxColorLabel->setVisible(false);
    ui_.minColorLabel->setVisible(false);
  } else {
    ui_.max_color->setVisible(true);
    ui_.min_color->setVisible(true);
    ui_.maxColorLabel->setVisible(true);
    ui_.minColorLabel->setVisible(true);
  }
  UpdateColors();
}

void LaserScanPlugin::Transform()
{
  bool all_transformed = true;
  for (auto & scan : scans_) {
    if (!scan.transformed) {
      swri_transform_util::Transform transform;

      if (GetScanTransform(scan, transform) ) {
        scan.transformed = true;

        for (auto & point : scan.points) {
          point.transformed_point = transform * point.point;
        }
      } else {
        PrintError("No transform between " + scan.source_frame_ + " and " + target_frame_);
        all_transformed = false;
      }
    }
  }
  if (initialized_ && all_transformed) {
    PrintInfo("OK");
  }
  // Z color is based on transformed color, so it is dependent on the
  // transform
  if (ui_.color_transformer->currentIndex() == COLOR_Z) {
    UpdateColors();
  }
}

void LaserScanPlugin::LoadConfig(
  const YAML::Node & node,
  const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (const auto value = ReadSetting<std::string>(node, "topic")) {
    std::string trimmed = TrimString(*value);
    ui_.topic->setText(trimmed.c_str());
  }
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);

  if (const auto value = ReadSetting<size_t>(node, "size")) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.pointSize->setValue(static_cast<int>(*value));
    point_size_ = static_cast<size_t>(ui_.pointSize->value());
  }

  if (const auto value = ReadSetting<size_t>(node, "buffer_size")) {
    ui_.bufferSize->setValue(static_cast<int>(*value));
    buffer_size_ = static_cast<size_t>(ui_.bufferSize->value());
  }

  if (const auto color_transformer = ReadSetting<std::string>(node, "color_transformer")) {
    if (*color_transformer == "Intensity") {
      ui_.color_transformer->setCurrentIndex(COLOR_INTENSITY);
    } else if (*color_transformer == "Range") {
      ui_.color_transformer->setCurrentIndex(COLOR_RANGE);
    } else if (*color_transformer == "X Axis") {
      ui_.color_transformer->setCurrentIndex(COLOR_X);
    } else if (*color_transformer == "Y Axis") {
      ui_.color_transformer->setCurrentIndex(COLOR_Y);
    } else if (*color_transformer == "Z Axis") {
      ui_.color_transformer->setCurrentIndex(COLOR_Z);
    } else {
      ui_.color_transformer->setCurrentIndex(COLOR_FLAT);
    }
  }

  if (const auto min_color_str = ReadSetting<std::string>(node, "min_color")) {
    ui_.min_color->setColor(QColor(min_color_str->c_str()));
  }

  if (const auto max_color_str = ReadSetting<std::string>(node, "max_color")) {
    ui_.max_color->setColor(QColor(max_color_str->c_str()));
  }

  if (const auto value = ReadSetting<double>(node, "value_min")) {
    ui_.minValue->setValue(*value);
    min_value_ = ui_.minValue->value();
  }

  if (const auto value = ReadSetting<double>(node, "value_max")) {
    ui_.maxValue->setValue(*value);
    max_value_ = ui_.maxValue->value();
  }

  if (const auto value = ReadSetting<double>(node, "alpha")) {
    ui_.alpha->setValue(*value);
    alpha_ = ui_.alpha->value();
  }

  if (const auto use_rainbow = ReadSetting<bool>(node, "use_rainbow")) {
    ui_.use_rainbow->setChecked(*use_rainbow);
  }

  // UseRainbowChanged must be called *before* ColorTransformerChanged
  UseRainbowChanged(ui_.use_rainbow->checkState());
  // ColorTransformerChanged will also update colors of all points
  ColorTransformerChanged(ui_.color_transformer->currentIndex());
}

void LaserScanPlugin::ColorTransformerChanged(int index)
{
  RCLCPP_DEBUG(Logger(), "Color transformer changed to %d", index);
  switch (index) {
    case COLOR_FLAT:
      ui_.min_color->setVisible(true);
      ui_.max_color->setVisible(false);
      ui_.maxColorLabel->setVisible(false);
      ui_.minColorLabel->setVisible(false);
      ui_.minValueLabel->setVisible(false);
      ui_.maxValueLabel->setVisible(false);
      ui_.minValue->setVisible(false);
      ui_.maxValue->setVisible(false);
      ui_.use_rainbow->setVisible(false);
      break;
    case COLOR_INTENSITY:    // Intensity
    case COLOR_RANGE:    // Range
    case COLOR_X:    // X Axis
    case COLOR_Y:    // Y Axis
    case COLOR_Z:    // Z axis
    default:
      ui_.min_color->setVisible(!ui_.use_rainbow->isChecked());
      ui_.max_color->setVisible(!ui_.use_rainbow->isChecked());
      ui_.maxColorLabel->setVisible(!ui_.use_rainbow->isChecked());
      ui_.minColorLabel->setVisible(!ui_.use_rainbow->isChecked());
      ui_.minValueLabel->setVisible(true);
      ui_.maxValueLabel->setVisible(true);
      ui_.minValue->setVisible(true);
      ui_.maxValue->setVisible(true);
      ui_.use_rainbow->setVisible(true);
      break;
  }
  UpdateColors();
}

/**
   * Coerces alpha to [0.0, 1.0] and stores it in alpha_
   */
void LaserScanPlugin::AlphaEdited(double val)
{
  alpha_ = std::max(0.0f, std::min(static_cast<float>(val), 1.0f));
}

void LaserScanPlugin::SaveConfig(
  YAML::Emitter & emitter,
  const std::string & /*path*/)
{
  std::string trimmed = TrimString(ui_.topic->text().toStdString());

  emitter << YAML::Key << "topic" <<
    YAML::Value << trimmed;
  emitter << YAML::Key << "size" <<
    YAML::Value << ui_.pointSize->value();
  emitter << YAML::Key << "buffer_size" <<
    YAML::Value << ui_.bufferSize->value();
  emitter << YAML::Key << "alpha" <<
    YAML::Value << ui_.alpha->value();
  emitter << YAML::Key << "color_transformer" <<
    YAML::Value << ui_.color_transformer->currentText().toStdString();
  emitter << YAML::Key << "min_color" <<
    YAML::Value << ui_.min_color->color().name().toStdString();
  emitter << YAML::Key << "max_color" <<
    YAML::Value << ui_.max_color->color().name().toStdString();
  emitter << YAML::Key << "value_min" <<
    YAML::Value << ui_.minValue->value();
  emitter << YAML::Key << "value_max" <<
    YAML::Value << ui_.maxValue->value();
  emitter << YAML::Key << "use_rainbow" <<
    YAML::Value << ui_.use_rainbow->isChecked();
  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
