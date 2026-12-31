// *****************************************************************************
//
// Copyright (c) 2019, Southwest Research Institute® (SwRI®)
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

#include <mapviz_plugins/float_plugin.hpp>

#include <QBrush>
#include <QComboBox>
#include <QFontDialog>
#include <QLineEdit>
#include <QOpenGLWidget>
#include <QPen>
#include <QPoint>
#include <QPushButton>
#include <QSizeF>
#include <QSpinBox>
#include <QTransform>
#include <QWidget>
#include <Qt>

#include <functional>
#include <memory>
#include <optional>

#include <mapviz/color_button.hpp>
#include <mapviz/qt_font_compat.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <mapviz_plugins/topic_type_watcher.hpp>
#include <pluginlib/class_list_macros.hpp>
#include "yaml-cpp/yaml.h"

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::FloatPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
const char * FloatPlugin::COLOR_KEY = "color";
const char * FloatPlugin::FONT_KEY = "font";
const char * FloatPlugin::TOPIC_KEY = "topic";
const char * FloatPlugin::ANCHOR_KEY = "anchor";
const char * FloatPlugin::UNITS_KEY = "units";
const char * FloatPlugin::OFFSET_X_KEY = "offset_x";
const char * FloatPlugin::OFFSET_Y_KEY = "offset_y";
const char * FloatPlugin::POSTFIX_KEY = "postfix_text";

FloatPlugin::FloatPlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  anchor_(TOP_LEFT),
  units_(PIXELS),
  offset_x_(0),
  offset_y_(0),
  type_watcher_(SupportedTypes()),
  has_message_(false),
  has_painted_(false),
  color_(Qt::black)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  QObject::connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
  QObject::connect(ui_.anchor, SIGNAL(textActivated(QString)), this, SLOT(SetAnchor(QString)));
  QObject::connect(ui_.units, SIGNAL(textActivated(QString)), this, SLOT(SetUnits(QString)));
  QObject::connect(ui_.offsetx, SIGNAL(valueChanged(int)), this, SLOT(SetOffsetX(int)));
  QObject::connect(ui_.offsety, SIGNAL(valueChanged(int)), this, SLOT(SetOffsetY(int)));
  QObject::connect(ui_.font_button, SIGNAL(clicked()), this, SLOT(SelectFont()));
  QObject::connect(ui_.color, SIGNAL(colorEdited(const QColor&)), this, SLOT(SelectColor()));
  QObject::connect(ui_.postfix, SIGNAL(editingFinished()), this, SLOT(PostfixEdited()));

  font_.setFamily(tr("Helvetica"));
  ui_.font_button->setFont(font_);
  ui_.font_button->setText(font_.family());

  ui_.color->setColor(color_);

  // Otherwise a postfix with an HTML tag in it is shown as formatted text.
  message_.setTextFormat(Qt::PlainText);
}

bool FloatPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  return true;
}

void FloatPlugin::Draw(double, double, double)
{
  // This plugin doesn't do any OpenGL drawing.
}

void FloatPlugin::Paint(QPainter * painter, double, double, double)
{
  if (has_message_) {
    painter->save();
    painter->resetTransform();
    painter->setFont(font_);

    if (!has_painted_) {
      // After the first time we get a new message, we do not know how wide it's
      // going to be when rendered, so we can't accurately calculate the top left
      // coordinate if it's offset from the right or bottom borders.
      // The easiest workaround I've found for this is to draw it once using
      // a completely transparent pen, which will cause the QStaticText class to
      // know how wide it is; then we can recalculate the offsets and draw it
      // again with a visible pen.
      QPen invisPen(QBrush(Qt::transparent), 1);
      painter->setPen(invisPen);
      PaintText(painter);
      has_painted_ = true;
    }
    QPen pen(QBrush(color_), 1);
    painter->setPen(pen);
    PaintText(painter);

    painter->restore();
    PrintInfo("OK");
  } else {
    PrintWarning("No messages received");
  }
}

void FloatPlugin::PaintText(QPainter * painter)
{
  // Calculate the correct offsets and dimensions
  int x_offset = offset_x_;
  int y_offset = offset_y_;
  if (units_ == PERCENT) {
    x_offset = static_cast<int>(static_cast<float>(offset_x_ * canvas_->width()) / 100.0);
    y_offset = static_cast<int>(static_cast<float>(offset_y_ * canvas_->height()) / 100.0);
  }

  int right = static_cast<int>(static_cast<float>(canvas_->width()) - message_.size().width()) -
    x_offset;
  int bottom = static_cast<int>(static_cast<float>(canvas_->height()) - message_.size().height()) -
    y_offset;
  int yCenter = static_cast<int>(static_cast<float>(canvas_->height()) / 2.0 -
    message_.size().height() / 2.0) + y_offset;
  int xCenter = static_cast<int>(static_cast<float>(canvas_->width()) / 2.0 -
    message_.size().width() / 2.0) + x_offset;

  QPoint ulPoint;

  switch (anchor_) {
    case TOP_LEFT:
      ulPoint.setX(x_offset);
      ulPoint.setY(y_offset);
      break;
    case TOP_CENTER:
      ulPoint.setX(xCenter);
      ulPoint.setY(y_offset);
      break;
    case TOP_RIGHT:
      ulPoint.setX(right);
      ulPoint.setY(y_offset);
      break;
    case CENTER_LEFT:
      ulPoint.setX(x_offset);
      ulPoint.setY(yCenter);
      break;
    case CENTER:
      ulPoint.setX(xCenter);
      ulPoint.setY(yCenter);
      break;
    case CENTER_RIGHT:
      ulPoint.setX(right);
      ulPoint.setY(yCenter);
      break;
    case BOTTOM_LEFT:
      ulPoint.setX(x_offset);
      ulPoint.setY(bottom);
      break;
    case BOTTOM_CENTER:
      ulPoint.setX(xCenter);
      ulPoint.setY(bottom);
      break;
    case BOTTOM_RIGHT:
      ulPoint.setX(right);
      ulPoint.setY(bottom);
      break;
  }
  painter->drawStaticText(ulPoint, message_);
}

void FloatPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (const auto value = ReadSetting<std::string>(node, TOPIC_KEY)) {
    ui_.topic->setText(QString(value->c_str()));
  }
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);

  if (const auto value = ReadSetting<std::string>(node, FONT_KEY)) {
    mapviz::FontFromString(QString(value->c_str()), font_);
    ui_.font_button->setFont(font_);
    ui_.font_button->setText(font_.family());
  }

  if (const auto value = ReadSetting<std::string>(node, COLOR_KEY)) {
    color_ = QColor(value->c_str());
    ui_.color->setColor(QColor(color_.name().toStdString().c_str()));
  }

  if (const auto anchor = ReadSetting<std::string>(node, ANCHOR_KEY)) {
    ui_.anchor->setCurrentIndex(ui_.anchor->findText(anchor->c_str()));
    SetAnchor(anchor->c_str());
  }

  if (const auto units = ReadSetting<std::string>(node, UNITS_KEY)) {
    ui_.units->setCurrentIndex(ui_.units->findText(units->c_str()));
    SetUnits(units->c_str());
  }

  if (const auto value = ReadSetting<int>(node, OFFSET_X_KEY)) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.offsetx->setValue(*value);
    offset_x_ = ui_.offsetx->value();
  }

  if (const auto value = ReadSetting<int>(node, OFFSET_Y_KEY)) {
    ui_.offsety->setValue(*value);
    offset_y_ = ui_.offsety->value();
  }

  if (const auto value = ReadSetting<std::string>(node, POSTFIX_KEY)) {
    postfix_ = *value;
    ui_.postfix->setText(QString(postfix_.c_str()));
    UpdateText();
  }
}

void FloatPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << FONT_KEY << YAML::Value << font_.toString().toStdString();
  emitter << YAML::Key << COLOR_KEY << YAML::Value << color_.name().toStdString();
  emitter << YAML::Key << TOPIC_KEY << YAML::Value << ui_.topic->text().toStdString();
  emitter << YAML::Key << ANCHOR_KEY << YAML::Value << AnchorToString(anchor_);
  emitter << YAML::Key << UNITS_KEY << YAML::Value << UnitsToString(units_);
  emitter << YAML::Key << OFFSET_X_KEY << YAML::Value << offset_x_;
  emitter << YAML::Key << OFFSET_Y_KEY << YAML::Value << offset_y_;
  emitter << YAML::Key << POSTFIX_KEY << YAML::Value << postfix_;
  SaveQosConfig(emitter, qos_);
}

QWidget * FloatPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);
  return config_widget_;
}

void FloatPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void FloatPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void FloatPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

void FloatPlugin::SelectColor()
{
  color_ = ui_.color->color();
}

void FloatPlugin::PostfixEdited()
{
  postfix_ = ui_.postfix->text().toStdString();
  UpdateText();
}

void FloatPlugin::SelectFont()
{
  bool ok;
  QFont font = QFontDialog::getFont(&ok, font_, canvas_);
  if (ok) {
    font_ = font;
    message_.prepare(QTransform(), font_);
    ui_.font_button->setFont(font_);
    ui_.font_button->setText(font_.family());
  }
}

std::vector<std::string> FloatPlugin::SupportedTypes()
{
  return {
    "std_msgs/msg/Float32",
    "std_msgs/msg/Float64",
    "marti_common_msgs/msg/Float32Stamped",
    "marti_common_msgs/msg/Float64Stamped",
    "marti_sensor_msgs/msg/Velocity"};
}

void FloatPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    SupportedTypes(),
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void FloatPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void FloatPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    has_message_ = false;
    PrintWarning("No messages received");

    float32_sub_.reset();
    float64_sub_.reset();
    float32_stamped_sub_.reset();
    float64_stamped_sub_.reset();
    velocity_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    // Subscribing to one topic under several types fails on some middleware,
    // so subscribe with the one type the topic is published with.
    type_watcher_.Watch(
      topic_, TopicSource(),
      [this](const std::string & type) {SubscribeWithType(type);});
  }
}

void FloatPlugin::SubscribeWithType(const std::string & type)
{
  // Subscribe() delivers each message to handleFloat() on the GUI thread,
  // where plugin state may be touched without locking.
  if (type == "std_msgs/msg/Float32") {
    Subscribe<std_msgs::msg::Float32>(
      topic_, qos_, float32_sub_,
      [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
        handleFloat(msg->data);
      });
  } else if (type == "std_msgs/msg/Float64") {
    Subscribe<std_msgs::msg::Float64>(
      topic_, qos_, float64_sub_,
      [this](std_msgs::msg::Float64::ConstSharedPtr msg) {
        handleFloat(msg->data);
      });
  } else if (type == "marti_common_msgs/msg/Float32Stamped") {
    Subscribe<marti_common_msgs::msg::Float32Stamped>(
      topic_, qos_, float32_stamped_sub_,
      [this](marti_common_msgs::msg::Float32Stamped::ConstSharedPtr msg) {
        handleFloat(msg->value);
      });
  } else if (type == "marti_common_msgs/msg/Float64Stamped") {
    Subscribe<marti_common_msgs::msg::Float64Stamped>(
      topic_, qos_, float64_stamped_sub_,
      [this](marti_common_msgs::msg::Float64Stamped::ConstSharedPtr msg) {
        handleFloat(msg->value);
      });
  } else if (type == "marti_sensor_msgs/msg/Velocity") {
    Subscribe<marti_sensor_msgs::msg::Velocity>(
      topic_, qos_, velocity_sub_,
      [this](marti_sensor_msgs::msg::Velocity::ConstSharedPtr msg) {
        handleFloat(msg->velocity);
      });
  }
  RCLCPP_INFO(Logger(), "Subscribing to %s (%s)", topic_.c_str(), type.c_str());
}

void FloatPlugin::SetAnchor(QString anchor)
{
  if (anchor == "top left") {
    anchor_ = TOP_LEFT;
  } else if (anchor == "top center") {
    anchor_ = TOP_CENTER;
  } else if (anchor == "top right") {
    anchor_ = TOP_RIGHT;
  } else if (anchor == "center left") {
    anchor_ = CENTER_LEFT;
  } else if (anchor == "center") {
    anchor_ = CENTER;
  } else if (anchor == "center right") {
    anchor_ = CENTER_RIGHT;
  } else if (anchor == "bottom left") {
    anchor_ = BOTTOM_LEFT;
  } else if (anchor == "bottom center") {
    anchor_ = BOTTOM_CENTER;
  } else if (anchor == "bottom right") {
    anchor_ = BOTTOM_RIGHT;
  }
}

void FloatPlugin::SetUnits(QString units)
{
  if (units == "pixels") {
    units_ = PIXELS;
  } else if (units == "percent") {
    units_ = PERCENT;
  }
}

void FloatPlugin::SetOffsetX(int offset)
{
  offset_x_ = offset;
}

void FloatPlugin::SetOffsetY(int offset)
{
  offset_y_ = offset;
}

void FloatPlugin::handleFloat(double value)
{
  value_ = value;
  has_message_ = true;
  initialized_ = true;
  UpdateText();
}

void FloatPlugin::UpdateText()
{
  if (!has_message_) {
    return;
  }
  const std::string text = std::to_string(value_) + postfix_;
  message_.setText(QString::fromStdString(text));
  message_.prepare(QTransform(), font_);
  has_painted_ = false;
}

std::string FloatPlugin::AnchorToString(FloatPlugin::Anchor anchor)
{
  std::string anchor_string = "top left";

  if (anchor == TOP_LEFT) {
    anchor_string = "top left";
  } else if (anchor == TOP_CENTER) {
    anchor_string = "top center";
  } else if (anchor == TOP_RIGHT) {
    anchor_string = "top right";
  } else if (anchor == CENTER_LEFT) {
    anchor_string = "center left";
  } else if (anchor == CENTER) {
    anchor_string = "center";
  } else if (anchor == CENTER_RIGHT) {
    anchor_string = "center right";
  } else if (anchor == BOTTOM_LEFT) {
    anchor_string = "bottom left";
  } else if (anchor == BOTTOM_CENTER) {
    anchor_string = "bottom center";
  } else if (anchor == BOTTOM_RIGHT) {
    anchor_string = "bottom right";
  }

  return anchor_string;
}

std::string FloatPlugin::UnitsToString(FloatPlugin::Units units)
{
  std::string units_string = "pixels";

  if (units == PIXELS) {
    units_string = "pixels";
  } else if (units == PERCENT) {
    units_string = "percent";
  }

  return units_string;
}
}  // namespace mapviz_plugins
