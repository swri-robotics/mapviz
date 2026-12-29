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

#include <mapviz_plugins/disparity_plugin.hpp>

// QT libraries
#include <QComboBox>
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QWidget>

#include <mapviz_plugins/image_size.hpp>
#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <mapviz/status_label.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include "yaml-cpp/yaml.h"

#ifdef USE_CVBRIDGE_H_FILES
#include "cv_bridge/cv_bridge.h"
#else
#include <cv_bridge/cv_bridge.hpp>
#endif

// C++ standard libraries
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::DisparityPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
DisparityPlugin::DisparityPlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  anchor_(TOP_LEFT),
  units_(PIXELS),
  offset_x_(0),
  offset_y_(0),
  width_(320),
  height_(240),
  has_image_(false),
  last_width_(0),
  last_height_(0),
  has_message_(false)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  QObject::connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
  QObject::connect(ui_.anchor, SIGNAL(textActivated(QString)), this, SLOT(SetAnchor(QString)));
  QObject::connect(ui_.units, SIGNAL(textActivated(QString)), this, SLOT(SetUnits(QString)));
  QObject::connect(ui_.offsetx, SIGNAL(valueChanged(int)), this, SLOT(SetOffsetX(int)));
  QObject::connect(ui_.offsety, SIGNAL(valueChanged(int)), this, SLOT(SetOffsetY(int)));
  QObject::connect(ui_.width, SIGNAL(valueChanged(int)), this, SLOT(SetWidth(int)));
  QObject::connect(ui_.height, SIGNAL(valueChanged(int)), this, SLOT(SetHeight(int)));
  QObject::connect(this, SIGNAL(VisibleChanged(bool)), this, SLOT(SetSubscription(bool)));
}

void DisparityPlugin::SetOffsetX(int offset)
{
  offset_x_ = offset;
}

void DisparityPlugin::SetOffsetY(int offset)
{
  offset_y_ = offset;
}

void DisparityPlugin::SetWidth(int width)
{
  width_ = width;
}

void DisparityPlugin::SetHeight(int height)
{
  height_ = height;
}

void DisparityPlugin::SetAnchor(QString anchor)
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

void DisparityPlugin::SetUnits(QString units)
{
  if (units == "pixels") {
    units_ = PIXELS;
  } else if (units == "percent") {
    units_ = PERCENT;
  }

  // Lowering the maximum also lowers a value above it.
  const int maximum = units_ == PERCENT ? 100 : 10000;
  ui_.width->setMaximum(maximum);
  ui_.height->setMaximum(maximum);
}
void DisparityPlugin::SetSubscription(bool visible)
{
  if (visible && !has_message_) {
    // The topic may have been changed or cleared while the display was hidden.
    PrintWarning("No messages received");
  }

  if (topic_.empty()) {
    return;
  } else if (!visible) {
    disparity_sub_.reset();
    RCLCPP_INFO(Logger(), "Dropped subscription to %s", topic_.c_str());
  } else {
    // Subscribe() delivers each message to handleDisparity() on the GUI
    // thread, where plugin state may be touched without locking.
    Subscribe<stereo_msgs::msg::DisparityImage>(
      topic_, qos_, disparity_sub_,
      [this](stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity) {
        handleDisparity(disparity);
      });

    RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
  }
}
void DisparityPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "stereo_msgs/msg/DisparityImage",
    qos_);

  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void DisparityPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void DisparityPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if (!this->Visible()) {
    PrintWarning("Topic is Hidden");
    initialized_ = false;
    has_message_ = false;
    topic_ = topic;
    qos_ = qos;
    disparity_sub_.reset();
    return;
  }
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    has_message_ = false;
    topic_ = topic;
    qos_ = qos;
    PrintWarning("No messages received");

    disparity_sub_.reset();

    if (!topic.empty()) {
      Subscribe<stereo_msgs::msg::DisparityImage>(
        topic_, qos, disparity_sub_,
        [this](stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity) {
          handleDisparity(disparity);
        });

      RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
    }
  }
}

void DisparityPlugin::handleDisparity(
  const stereo_msgs::msg::DisparityImage::ConstSharedPtr disparity)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  if (disparity->min_disparity == 0.0 && disparity->max_disparity == 0.0) {
    PrintError("Min and max disparity not set");
    has_image_ = false;
    return;
  }

  // The colors spread over the range, which has to be finite and not empty.
  if (!std::isfinite(disparity->min_disparity) || !std::isfinite(disparity->max_disparity) ||
    !(disparity->max_disparity > disparity->min_disparity))
  {
    PrintError("Invalid disparity range");
    has_image_ = false;
    return;
  }

  if (disparity->image.encoding != sensor_msgs::image_encodings::TYPE_32FC1) {
    PrintError("Invalid encoding");
    has_image_ = false;
    return;
  }

  // cv_bridge before 4.1.1 lets through an image whose sizes multiply past
  // 32 bits, and the rows were then read past the end of its data.
  const std::string size_error = CheckImageSize(disparity->image);
  if (!size_error.empty()) {
    PrintError(size_error);
    has_image_ = false;
    return;
  }

  disparity_ = *disparity;

  // Colormap and display the disparity image
  float min_disparity = disparity->min_disparity;
  float max_disparity = disparity->max_disparity;
  float multiplier = 255.0f / (max_disparity - min_disparity);

  // cv_bridge rejects an image whose data doesn't match its size and step.
  // Uncaught, that exception would end the GUI thread's event loop.
  cv_bridge::CvImageConstPtr cv_disparity;
  try {
    cv_disparity = cv_bridge::toCvShare(disparity->image, disparity);
  } catch (const cv_bridge::Exception & e) {
    PrintError(e.what());
    has_image_ = false;
    return;
  } catch (const cv::Exception & e) {
    // OpenCV checks more than cv_bridge does, such as that the step holds a
    // whole row.
    PrintError("Could not read the disparity image: " + e.err);
    has_image_ = false;
    return;
  }
  // Scaling an empty image to the display throws.
  if (cv_disparity->image.empty()) {
    PrintError("The disparity image is empty");
    has_image_ = false;
    return;
  }

  disparity_color_.create(disparity->image.height, disparity->image.width);

  for (int row = 0; row < disparity_color_.rows; row++) {
    const float * d = cv_disparity->image.ptr<float>(row);
    for (int col = 0; col < disparity_color_.cols; col++) {
      // Clamp before converting: stereo matchers mark invalid pixels with NaN
      // or infinity, which can't be converted to an int.  NaN gets the
      // lowest color.
      const float scaled = (d[col] - min_disparity) * multiplier + 0.5f;
      const int index = scaled >= 255.0f ? 255 : (scaled >= 0.0f ? static_cast<int>(scaled) : 0);
      // Fill as BGR
      disparity_color_(row, col)[2] = COLOR_MAP[3 * index + 0];
      disparity_color_(row, col)[1] = COLOR_MAP[3 * index + 1];
      disparity_color_(row, col)[0] = COLOR_MAP[3 * index + 2];
    }
  }

  last_width_ = 0;
  last_height_ = 0;

  has_image_ = true;
}

void DisparityPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void DisparityPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void DisparityPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * DisparityPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool DisparityPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  return true;
}

cv::Size2d DisparityPlugin::DrawnSize() const
{
  double width = width_;
  double height = height_;
  if (units_ == PERCENT) {
    width = width_ * canvas_->width() / 100.0;
    height = height_ * canvas_->height() / 100.0;
  }

  return LimitDrawnSize(width, height);
}

void DisparityPlugin::ScaleImage(double width, double height)
{
  if (!has_image_) {
    return;
  }

  cv::resize(disparity_color_, scaled_image_, cv::Size2f(width, height), 0, 0, cv::INTER_AREA);
}

void DisparityPlugin::DrawIplImage(cv::Mat * image)
{
  // TODO(malban): glTexture2D may be more efficient than glDrawPixels

  if (!has_image_) {
    return;
  }

  if (image == NULL) {
    return;
  }

  if (image->cols == 0 || image->rows == 0) {
    return;
  }

  GLenum format;
  switch (image->channels()) {
    case 1:
      format = GL_LUMINANCE;
      break;
    case 2:
      format = GL_LUMINANCE_ALPHA;
      break;
    case 3:
      format = GL_BGR;
      break;
    default:
      return;
  }

  glPixelZoom(1.0, -1.0f);
  // The rows are packed; OpenGL otherwise expects each to start on a 4 byte
  // boundary, which a BGR row only does when its width is a multiple of 4.
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glDrawPixels(image->cols, image->rows, format, GL_UNSIGNED_BYTE, image->ptr());
  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);

  PrintInfo("OK");
}

void DisparityPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  // Calculate the correct offsets and dimensions
  double x_offset = offset_x_;
  double y_offset = offset_y_;
  if (units_ == PERCENT) {
    x_offset = offset_x_ * canvas_->width() / 100.0;
    y_offset = offset_y_ * canvas_->height() / 100.0;
  }
  const cv::Size2d size = DrawnSize();
  const double width = size.width;
  const double height = size.height;

  // Scale the source image if necessary
  if (width != last_width_ || height != last_height_) {
    ScaleImage(width, height);
  }

  // Calculate the correct render position
  double x_pos = 0;
  double y_pos = 0;
  if (anchor_ == TOP_LEFT) {
    x_pos = x_offset;
    y_pos = y_offset;
  } else if (anchor_ == TOP_CENTER) {
    x_pos = (canvas_->width() - width) / 2.0 + x_offset;
    y_pos = y_offset;
  } else if (anchor_ == TOP_RIGHT) {
    x_pos = canvas_->width() - width - x_offset;
    y_pos = y_offset;
  } else if (anchor_ == CENTER_LEFT) {
    x_pos = x_offset;
    y_pos = (canvas_->height() - height) / 2.0 + y_offset;
  } else if (anchor_ == CENTER) {
    x_pos = (canvas_->width() - width) / 2.0 + x_offset;
    y_pos = (canvas_->height() - height) / 2.0 + y_offset;
  } else if (anchor_ == CENTER_RIGHT) {
    x_pos = canvas_->width() - width - x_offset;
    y_pos = (canvas_->height() - height) / 2.0 + y_offset;
  } else if (anchor_ == BOTTOM_LEFT) {
    x_pos = x_offset;
    y_pos = canvas_->height() - height - y_offset;
  } else if (anchor_ == BOTTOM_CENTER) {
    x_pos = (canvas_->width() - width) / 2.0 + x_offset;
    y_pos = canvas_->height() - height - y_offset;
  } else if (anchor_ == BOTTOM_RIGHT) {
    x_pos = canvas_->width() - width - x_offset;
    y_pos = canvas_->height() - height - y_offset;
  }

  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  glOrtho(0, canvas_->width(), canvas_->height(), 0, -0.5f, 0.5f);

  glRasterPos2d(x_pos, y_pos);

  DrawIplImage(&scaled_image_);

  glPopMatrix();

  last_width_ = width;
  last_height_ = height;
}

void DisparityPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);

  if (const auto topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(topic->c_str());
  }
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);

  if (const auto anchor = ReadSetting<std::string>(node, "anchor")) {
    ui_.anchor->setCurrentIndex(ui_.anchor->findText(anchor->c_str()));
    SetAnchor(anchor->c_str());
  }

  if (const auto units = ReadSetting<std::string>(node, "units")) {
    ui_.units->setCurrentIndex(ui_.units->findText(units->c_str()));
    SetUnits(units->c_str());
  }

  if (const auto value = ReadSetting<int>(node, "offset_x")) {
    // The widget clamps a hand-edited value to its range, but only signals
    // when what it shows changes, so take the value back from it.
    ui_.offsetx->setValue(*value);
    offset_x_ = ui_.offsetx->value();
  }

  if (const auto value = ReadSetting<int>(node, "offset_y")) {
    ui_.offsety->setValue(*value);
    offset_y_ = ui_.offsety->value();
  }

  if (const auto value = ReadSetting<int>(node, "width")) {
    ui_.width->setValue(*value);
    width_ = ui_.width->value();
  }

  if (const auto value = ReadSetting<int>(node, "height")) {
    ui_.height->setValue(*value);
    height_ = ui_.height->value();
  }
}

void DisparityPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "topic" << YAML::Value << ui_.topic->text().toStdString();
  emitter << YAML::Key << "anchor" << YAML::Value << AnchorToString(anchor_);
  emitter << YAML::Key << "units" << YAML::Value << UnitsToString(units_);
  emitter << YAML::Key << "offset_x" << YAML::Value << offset_x_;
  emitter << YAML::Key << "offset_y" << YAML::Value << offset_y_;
  emitter << YAML::Key << "width" << YAML::Value << width_;
  emitter << YAML::Key << "height" << YAML::Value << height_;
  SaveQosConfig(emitter, qos_);
}

std::string DisparityPlugin::AnchorToString(Anchor anchor)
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

std::string DisparityPlugin::UnitsToString(Units units)
{
  std::string units_string = "pixels";

  if (units == PIXELS) {
    units_string = "pixels";
  } else if (units == PERCENT) {
    units_string = "percent";
  }

  return units_string;
}

const unsigned char DisparityPlugin::COLOR_MAP[768] =
{150, 150, 150,
  107, 0, 12,
  106, 0, 18,
  105, 0, 24,
  103, 0, 30,
  102, 0, 36,
  101, 0, 42,
  99, 0, 48,
  98, 0, 54,
  97, 0, 60,
  96, 0, 66,
  94, 0, 72,
  93, 0, 78,
  92, 0, 84,
  91, 0, 90,
  89, 0, 96,
  88, 0, 102,
  87, 0, 108,
  85, 0, 114,
  84, 0, 120,
  83, 0, 126,
  82, 0, 131,
  80, 0, 137,
  79, 0, 143,
  78, 0, 149,
  77, 0, 155,
  75, 0, 161,
  74, 0, 167,
  73, 0, 173,
  71, 0, 179,
  70, 0, 185,
  69, 0, 191,
  68, 0, 197,
  66, 0, 203,
  65, 0, 209,
  64, 0, 215,
  62, 0, 221,
  61, 0, 227,
  60, 0, 233,
  59, 0, 239,
  57, 0, 245,
  56, 0, 251,
  55, 0, 255,
  54, 0, 255,
  52, 0, 255,
  51, 0, 255,
  50, 0, 255,
  48, 0, 255,
  47, 0, 255,
  46, 0, 255,
  45, 0, 255,
  43, 0, 255,
  42, 0, 255,
  41, 0, 255,
  40, 0, 255,
  38, 0, 255,
  37, 0, 255,
  36, 0, 255,
  34, 0, 255,
  33, 0, 255,
  32, 0, 255,
  31, 0, 255,
  29, 0, 255,
  28, 0, 255,
  27, 0, 255,
  26, 0, 255,
  24, 0, 255,
  23, 0, 255,
  22, 0, 255,
  20, 0, 255,
  19, 0, 255,
  18, 0, 255,
  17, 0, 255,
  15, 0, 255,
  14, 0, 255,
  13, 0, 255,
  11, 0, 255,
  10, 0, 255,
  9, 0, 255,
  8, 0, 255,
  6, 0, 255,
  5, 0, 255,
  4, 0, 255,
  3, 0, 255,
  1, 0, 255,
  0, 4, 255,
  0, 10, 255,
  0, 16, 255,
  0, 22, 255,
  0, 28, 255,
  0, 34, 255,
  0, 40, 255,
  0, 46, 255,
  0, 52, 255,
  0, 58, 255,
  0, 64, 255,
  0, 70, 255,
  0, 76, 255,
  0, 82, 255,
  0, 88, 255,
  0, 94, 255,
  0, 100, 255,
  0, 106, 255,
  0, 112, 255,
  0, 118, 255,
  0, 124, 255,
  0, 129, 255,
  0, 135, 255,
  0, 141, 255,
  0, 147, 255,
  0, 153, 255,
  0, 159, 255,
  0, 165, 255,
  0, 171, 255,
  0, 177, 255,
  0, 183, 255,
  0, 189, 255,
  0, 195, 255,
  0, 201, 255,
  0, 207, 255,
  0, 213, 255,
  0, 219, 255,
  0, 225, 255,
  0, 231, 255,
  0, 237, 255,
  0, 243, 255,
  0, 249, 255,
  0, 255, 255,
  0, 255, 249,
  0, 255, 243,
  0, 255, 237,
  0, 255, 231,
  0, 255, 225,
  0, 255, 219,
  0, 255, 213,
  0, 255, 207,
  0, 255, 201,
  0, 255, 195,
  0, 255, 189,
  0, 255, 183,
  0, 255, 177,
  0, 255, 171,
  0, 255, 165,
  0, 255, 159,
  0, 255, 153,
  0, 255, 147,
  0, 255, 141,
  0, 255, 135,
  0, 255, 129,
  0, 255, 124,
  0, 255, 118,
  0, 255, 112,
  0, 255, 106,
  0, 255, 100,
  0, 255, 94,
  0, 255, 88,
  0, 255, 82,
  0, 255, 76,
  0, 255, 70,
  0, 255, 64,
  0, 255, 58,
  0, 255, 52,
  0, 255, 46,
  0, 255, 40,
  0, 255, 34,
  0, 255, 28,
  0, 255, 22,
  0, 255, 16,
  0, 255, 10,
  0, 255, 4,
  2, 255, 0,
  8, 255, 0,
  14, 255, 0,
  20, 255, 0,
  26, 255, 0,
  32, 255, 0,
  38, 255, 0,
  44, 255, 0,
  50, 255, 0,
  56, 255, 0,
  62, 255, 0,
  68, 255, 0,
  74, 255, 0,
  80, 255, 0,
  86, 255, 0,
  92, 255, 0,
  98, 255, 0,
  104, 255, 0,
  110, 255, 0,
  116, 255, 0,
  122, 255, 0,
  128, 255, 0,
  133, 255, 0,
  139, 255, 0,
  145, 255, 0,
  151, 255, 0,
  157, 255, 0,
  163, 255, 0,
  169, 255, 0,
  175, 255, 0,
  181, 255, 0,
  187, 255, 0,
  193, 255, 0,
  199, 255, 0,
  205, 255, 0,
  211, 255, 0,
  217, 255, 0,
  223, 255, 0,
  229, 255, 0,
  235, 255, 0,
  241, 255, 0,
  247, 255, 0,
  253, 255, 0,
  255, 251, 0,
  255, 245, 0,
  255, 239, 0,
  255, 233, 0,
  255, 227, 0,
  255, 221, 0,
  255, 215, 0,
  255, 209, 0,
  255, 203, 0,
  255, 197, 0,
  255, 191, 0,
  255, 185, 0,
  255, 179, 0,
  255, 173, 0,
  255, 167, 0,
  255, 161, 0,
  255, 155, 0,
  255, 149, 0,
  255, 143, 0,
  255, 137, 0,
  255, 131, 0,
  255, 126, 0,
  255, 120, 0,
  255, 114, 0,
  255, 108, 0,
  255, 102, 0,
  255, 96, 0,
  255, 90, 0,
  255, 84, 0,
  255, 78, 0,
  255, 72, 0,
  255, 66, 0,
  255, 60, 0,
  255, 54, 0,
  255, 48, 0,
  255, 42, 0,
  255, 36, 0,
  255, 30, 0,
  255, 24, 0,
  255, 18, 0,
  255, 12, 0,
  255, 6, 0,
  255, 0, 0,
};
}   // namespace mapviz_plugins
