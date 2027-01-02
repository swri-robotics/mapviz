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

#include <mapviz_plugins/image_plugin.hpp>

// QT libraries
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QWidget>

// C++ standard libraries
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <image_transport/exception.hpp>
#include <image_transport/image_transport.hpp>
#include <mapviz/canvas_context.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/image_overlay.hpp>
#include <mapviz_plugins/image_size.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include "yaml-cpp/yaml.h"

// ROS libraries
#include <sensor_msgs/image_encodings.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::ImagePlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
ImagePlugin::ImagePlugin()
: MapvizPlugin(),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  // Cameras usually publish best effort, which a reliable subscription can't
  // receive; a best effort one receives from either.
  qos_(rmw_qos_profile_sensor_data),
  anchor_(TOP_LEFT),
  units_(PIXELS),
  offset_x_(0),
  offset_y_(0),
  width_(320),
  height_(240),
  transport_("default"),
  rotation_(0),
  force_resubscribe_(false),
  has_image_(false),
  last_width_(0),
  last_height_(0),
  original_aspect_ratio_(1.0),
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
  QObject::connect(ui_.width, SIGNAL(valueChanged(double)), this, SLOT(SetWidth(double)));
  QObject::connect(ui_.height, SIGNAL(valueChanged(double)), this, SLOT(SetHeight(double)));
  QObject::connect(this, SIGNAL(VisibleChanged(bool)), this, SLOT(SetSubscription(bool)));
  QObject::connect(ui_.keep_ratio, SIGNAL(toggled(bool)), this, SLOT(KeepRatioChanged(bool)));
  QObject::connect(
    ui_.transport_combo_box, SIGNAL(textActivated(const QString&)),
    this, SLOT(SetTransport(const QString&)));
  QObject::connect(ui_.rotation, SIGNAL(textActivated(QString)), this, SLOT(SetRotation(QString)));

  ui_.width->setKeyboardTracking(false);
  ui_.height->setKeyboardTracking(false);

  // Messages are received on the ROS spin thread but must be processed on
  // the GUI thread, which owns the plugin's state; these connections are
  // queued because the emitting thread differs from this object's thread.
  qRegisterMetaType<sensor_msgs::msg::Image::ConstSharedPtr>(
    "sensor_msgs::msg::Image::ConstSharedPtr");
  QObject::connect(
    this, &ImagePlugin::ImageReceived,
    this, [this](const sensor_msgs::msg::Image::ConstSharedPtr & image) {
      ReportExceptions("handling an image", [&]() {handleImage(image);});
    });
}

void ImagePlugin::SetOffsetX(int offset)
{
  offset_x_ = offset;
}

void ImagePlugin::SetOffsetY(int offset)
{
  offset_y_ = offset;
}

void ImagePlugin::SetWidth(double width)
{
  // Round based on units: 2 decimal places for percent, nearest whole number for pixels
  if (units_ == PERCENT) {
    width_ = std::round(width * 100.0) / 100.0;
  } else {
    width_ = std::round(width);
  }
  UpdateHeight();
}

void ImagePlugin::SetHeight(double height)
{
  // Round based on units: 2 decimal places for percent, nearest whole number for pixels
  if (units_ == PERCENT) {
    height_ = std::round(height * 100.0) / 100.0;
  } else {
    height_ = std::round(height);
  }
}

void ImagePlugin::SetAnchor(QString anchor)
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

void ImagePlugin::SetUnits(QString units)
{
  Units new_units;
  if (units == "pixels") {
    new_units = PIXELS;
  } else if (units == "percent") {
    new_units = PERCENT;
  } else {
    return;
  }

  // Convert the size before changing the widgets, which round it.  Choosing the
  // same units again signals this too.
  double width = width_;
  double height = height_;
  if (new_units != units_) {
    if (new_units == PIXELS) {
      width *= static_cast<double>(canvas_->width()) / 100.0;
      height *= static_cast<double>(canvas_->height()) / 100.0;
    } else {
      width *= 100.0 / static_cast<double>(canvas_->width());
      height *= 100.0 / static_cast<double>(canvas_->height());
    }
  }
  units_ = new_units;

  const auto show = [this](QDoubleSpinBox * spin_box, double value) {
      // The value can be over the new maximum until it is set.
      spin_box->setMaximum(10000);
      spin_box->setDecimals(units_ == PERCENT ? 1 : 0);
      spin_box->setSuffix(units_ == PERCENT ? " %" : " px");
      spin_box->setValue(value);
      spin_box->setMaximum(units_ == PERCENT ? 100 : 10000);
    };
  show(ui_.width, width);
  show(ui_.height, height);
  // The widgets only signal the values that change what they show.
  width_ = ui_.width->value();
  height_ = ui_.height->value();
  UpdateHeight();
}

void ImagePlugin::SetSubscription(bool visible)
{
  if (visible) {
    // Not Resubscribe(), which leaves other transports than the default alone.
    force_resubscribe_ = true;
    TopicEdited();
  } else if (!topic_.empty()) {
    image_sub_.shutdown();
    RCLCPP_INFO(Logger(), "Dropped subscription to %s", topic_.c_str());
  }
}

void ImagePlugin::SetTransport(const QString & transport)
{
  transport_ = transport.toStdString();
  RCLCPP_INFO(Logger(), "Changing image_transport to %s.", transport_.c_str());
  TopicEdited();
}

void ImagePlugin::KeepRatioChanged(bool checked)
{
  ui_.height->setEnabled(!checked);
  UpdateHeight();
}

void ImagePlugin::UpdateHeight()
{
  if (!has_image_ || !ui_.keep_ratio->isChecked()) {
    return;
  }
  double height = width_ * original_aspect_ratio_;
  if (units_ == PERCENT) {
    height *= static_cast<double>(canvas_->width()) / static_cast<double>(canvas_->height());
    // Round to 2 decimal places for percent
    height = std::round(height * 100.0) / 100.0;
  } else {
    // Round to nearest whole number for pixels
    height = std::round(height);
  }
  ui_.height->setValue(height);
}

void ImagePlugin::SetRotation(QString rotation)
{
  rotation_ = rotation.toInt();
  RotateImage();
}

void ImagePlugin::RotateImage()
{
  if (!has_image_) {
    return;
  }

  // Into a new image, because without a rotation this one is cv_image_'s.
  cv::Mat rotated;
  if (rotation_ == 90) {
    cv::rotate(cv_image_->image, rotated, cv::ROTATE_90_CLOCKWISE);
  } else if (rotation_ == 180) {
    cv::rotate(cv_image_->image, rotated, cv::ROTATE_180);
  } else if (rotation_ == 270) {
    cv::rotate(cv_image_->image, rotated, cv::ROTATE_90_COUNTERCLOCKWISE);
  } else {
    rotated = cv_image_->image;
  }
  rotated_image_ = rotated;

  // Scale it again
  last_width_ = 0;
  last_height_ = 0;
  original_aspect_ratio_ = static_cast<double>(rotated_image_.rows) /
    static_cast<double>(rotated_image_.cols);
  UpdateHeight();
}

void ImagePlugin::Resubscribe()
{
  // Mapviz calls this when its default transport changes.
  if (transport_ == "default") {
    force_resubscribe_ = true;
    TopicEdited();
  }
}

void ImagePlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "sensor_msgs/msg/Image",
    qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void ImagePlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void ImagePlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if (!this->Visible()) {
    PrintWarning("Topic is Hidden");
    initialized_ = false;
    has_message_ = false;
    // Force it to resubscribe next time it's made visible
    force_resubscribe_ = true;
    topic_ = topic;
    qos_ = qos;
    image_sub_.shutdown();
    return;
  }
  // Re-subscribe if either the topic or the image transport
  // have changed.
  if (force_resubscribe_ ||
    (topic != topic_) ||
    (image_sub_.getTransport() != transport_) ||
    !qosEqual(qos, qos_))
  {
    force_resubscribe_ = false;
    initialized_ = false;
    has_message_ = false;
    topic_ = topic;
    qos_ = qos;
    PrintWarning("No messages received");

    image_sub_.shutdown();

    if (!topic_.empty()) {
      // "default" is the transport ImageTransport::subscribe() would pick:
      // the node's image_transport parameter, which Mapviz sets from its
      // Default Image Transport menu.  Name it explicitly, since subscribe()
      // only takes a queue depth and applies its own QoS.
      std::string transport = transport_;
      if (transport == "default") {
        NodeUnsafe()->get_parameter_or<std::string>("image_transport", transport, "raw");
      }
      try {
        RCLCPP_DEBUG(
          Logger(), "Setting transport to %s on %s.",
          transport.c_str(), NodeUnsafe()->get_fully_qualified_name());

        // create_subscription() took rclcpp::Node* and a rmw_qos_profile_t
        // before image_common 6.4.0, and rclcpp::Node& with an rclcpp::QoS
        // from 6.4.0 onward.
#ifdef MAPVIZ_IMAGE_TRANSPORT_TAKES_NODE_REF
        image_sub_ = image_transport::create_subscription(
          *NodeUnsafe(),
          topic_,
          std::bind(&ImagePlugin::imageCallback, this, std::placeholders::_1),
          transport,
          rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(qos_), qos_));
#else
        image_sub_ = image_transport::create_subscription(
          NodeUnsafe().get(),
          topic_,
          std::bind(&ImagePlugin::imageCallback, this, std::placeholders::_1),
          transport,
          qos_);
#endif

        RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
      } catch (const rclcpp::exceptions::NameValidationError & e) {
        // image_transport creates the subscription with rclcpp, which rejects
        // names such as ones containing a space.
        image_sub_ = image_transport::Subscriber();
        ReportInvalidName(e);
      } catch (const rclcpp::exceptions::RCLError & e) {
        // image_transport resolves the name through rcl first, which reports
        // an invalid name as an RCLError instead.
        image_sub_ = image_transport::Subscriber();
        PrintError("Unable to subscribe to \"" + topic_ + "\": " + e.message);
      } catch (const image_transport::TransportLoadException &) {
        // The transport, from this display or from the image_transport
        // parameter, is not installed.
        image_sub_ = image_transport::Subscriber();
        PrintError("Image transport \"" + transport + "\" is not available");
      }
    }
  }
}

void ImagePlugin::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & image)
{
  // Runs on the ROS spin thread: hand the message to the GUI thread and
  // return immediately so message processing never blocks ROS spinning.
  Q_EMIT ImageReceived(image);
}

void ImagePlugin::handleImage(const sensor_msgs::msg::Image::ConstSharedPtr image)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // cv_bridge before 4.1.1 lets through an image whose sizes multiply past
  // 32 bits, and converting it read past the end of its data.
  const std::string size_error = CheckImageSize(*image);
  if (!size_error.empty()) {
    PrintError(size_error);
    return;
  }

  cv_bridge::CvImagePtr converted;
  try {
    converted = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8);
  } catch (const cv_bridge::Exception & e) {
    PrintError(e.what());
    return;
  } catch (const cv::Exception & e) {
    // OpenCV can't convert every image cv_bridge accepts, such as a YUV 4:2:2
    // image an odd number of pixels wide.
    PrintError("Could not convert the image to BGR8: " + e.err);
    return;
  } catch (const std::runtime_error & e) {
    // sensor_msgs::image_encodings throws this for an encoding it can't size,
    // such as "64F" with no channel count, and cv_bridge lets it through.
    PrintError(std::string("Could not convert the image to BGR8: ") + e.what());
    return;
  }
  // Scaling an empty image to the display throws; keep showing the last one.
  if (converted->image.empty()) {
    PrintError("The image is empty");
    return;
  }
  cv_image_ = converted;

  has_image_ = true;
  RotateImage();
}

void ImagePlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void ImagePlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void ImagePlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * ImagePlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool ImagePlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;

  return true;
}

void ImagePlugin::Shutdown()
{
  const mapviz::CanvasContext context(canvas_);
  ReleaseGl();
}

void ImagePlugin::ReleaseGl()
{
  overlay_.Release();
}

cv::Size2d ImagePlugin::DrawnSize() const
{
  double width = width_;
  double height = height_;
  if (units_ == PERCENT) {
    width = width_ * canvas_->width() / 100.0;
    height = height_ * canvas_->height() / 100.0;
  }

  if (ui_.keep_ratio->isChecked()) {
    height = original_aspect_ratio_ * width;
  }

  return LimitDrawnSize(width, height);
}

void ImagePlugin::ScaleImage(double width, double height)
{
  if (!has_image_) {
    return;
  }

  cv::resize(rotated_image_, scaled_image_, cv::Size2f(width, height), 0, 0, cv::INTER_AREA);
  overlay_.SetImage(scaled_image_);
}

void ImagePlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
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

  // Scale the source image if necessary, to the pixels of the screen, which a
  // scaled (HiDPI) display has more of.
  const double pixel_ratio = canvas_->devicePixelRatioF();
  const cv::Size2d scaled_size = LimitDrawnSize(width * pixel_ratio, height * pixel_ratio);
  if (scaled_size.width != last_width_ || scaled_size.height != last_height_) {
    ScaleImage(scaled_size.width, scaled_size.height);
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

  if (!scaled_image_.empty()) {
    overlay_.Draw(*canvas_, ImageOverlay::DevicePixels(x_pos, y_pos, size, pixel_ratio));
    PrintInfo("OK");
  }

  last_width_ = scaled_size.width;
  last_height_ = scaled_size.height;
}

void ImagePlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  // Note that image_transport should be loaded before the
  // topic to make sure the transport is set appropriately before we
  // subscribe.
  if (const auto value = ReadSetting<std::string>(node, "image_transport")) {
    transport_ = *value;
    int index = ui_.transport_combo_box->findText(QString::fromStdString(transport_) );
    if (index != -1) {
      ui_.transport_combo_box->setCurrentIndex(index);
    } else {
      RCLCPP_WARN(
        Logger(), "Saved image transport %s is unavailable.",
        transport_.c_str());
    }
  }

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

  if (const auto value = ReadSetting<double>(node, "width")) {
    ui_.width->setValue(*value);
    width_ = ui_.width->value();
  }

  if (const auto value = ReadSetting<double>(node, "height")) {
    ui_.height->setValue(*value);
    height_ = ui_.height->value();
  }

  if (const auto keep = ReadSetting<bool>(node, "keep_ratio")) {
    ui_.keep_ratio->setChecked(*keep);
  }

  if (const auto value = ReadSetting<int>(node, "rotation")) {
    rotation_ = *value;
    int index = ui_.rotation->findText(QString::number(rotation_));
    if (index != -1) {
      ui_.rotation->setCurrentIndex(index);
    }
  }
  RotateImage();
}

void ImagePlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "topic" << YAML::Value << ui_.topic->text().toStdString();
  emitter << YAML::Key << "anchor" << YAML::Value << AnchorToString(anchor_);
  emitter << YAML::Key << "units" << YAML::Value << UnitsToString(units_);
  emitter << YAML::Key << "offset_x" << YAML::Value << offset_x_;
  emitter << YAML::Key << "offset_y" << YAML::Value << offset_y_;
  emitter << YAML::Key << "width" << YAML::Value << width_;
  emitter << YAML::Key << "height" << YAML::Value << height_;
  emitter << YAML::Key << "keep_ratio" << YAML::Value << ui_.keep_ratio->isChecked();
  emitter << YAML::Key << "rotation" << YAML::Value << rotation_;
  emitter << YAML::Key << "image_transport" << YAML::Value << transport_;
  SaveQosConfig(emitter, qos_);
}

std::string ImagePlugin::AnchorToString(Anchor anchor)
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

std::string ImagePlugin::UnitsToString(Units units)
{
  std::string units_string = "pixels";

  if (units == PIXELS) {
    units_string = "pixels";
  } else if (units == PERCENT) {
    units_string = "percent";
  }

  return units_string;
}

void ImagePlugin::SetNode(rclcpp::Node & node)
{
  MapvizPlugin::SetNode(node);

  // As soon as we have a node, we can find the available image transports
  // and add them to our combo box.
#ifdef MAPVIZ_IMAGE_TRANSPORT_TAKES_NODE_REF
  image_transport::ImageTransport it(*NodeUnsafe());
#else
  image_transport::ImageTransport it(NodeUnsafe());
#endif
  std::vector<std::string> transports = it.getLoadableTransports();
  for (const std::string & transport : transports) {
    QString qtransport = QString::fromStdString(transport).replace("image_transport/", "");
    ui_.transport_combo_box->addItem(qtransport);
  }
}
}   // namespace mapviz_plugins
