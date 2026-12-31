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

#include <mapviz_plugins/point_click_publisher_plugin.hpp>

#include <QComboBox>
#include <QLineEdit>
#include <QList>
#include <QOpenGLWidget>
#include <QString>
#include <QStringList>
#include <QWidget>

// C++ Standard Libraries
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <mapviz_plugins/canvas_click_filter.hpp>
#include "swri_transform_util/frames.h"
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::PointClickPublisherPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
PointClickPublisherPlugin::PointClickPublisherPlugin()
: MapvizPlugin()
  , ui_()
  , config_widget_(new QWidget())
  , canvas_(nullptr)
{
  ui_.setupUi(config_widget_);

  connect(
    &click_filter_, SIGNAL(pointClicked(const QPointF&)),
    this, SLOT(pointClicked(const QPointF&)));
  connect(
    ui_.topic, SIGNAL(editingFinished()),
    this, SLOT(topicEdited()));

  frame_timer_.start(1000);
  connect(&frame_timer_, SIGNAL(timeout()), this, SLOT(updateFrames()));
}

PointClickPublisherPlugin::~PointClickPublisherPlugin()
{
  if (canvas_) {
    canvas_->removeEventFilter(&click_filter_);
  }
}

bool PointClickPublisherPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = dynamic_cast<mapviz::MapCanvas *>(canvas);
  canvas_->installEventFilter(&click_filter_);

  PrintInfo("Ready");

  return true;
}

void PointClickPublisherPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
}

void PointClickPublisherPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  if (const auto topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(QString::fromStdString(*topic));
    topicEdited();
  }

  if (const auto output_frame = ReadSetting<std::string>(node, "output_frame")) {
    // Saved empty if there were no frames to choose from.
    if (!output_frame->empty()) {
      const QString frame = QString::fromStdString(*output_frame);
      if (ui_.outputframe->findText(frame) < 0) {
        ui_.outputframe->addItem(frame);
      }
      ui_.outputframe->setCurrentIndex(ui_.outputframe->findText(frame));
    }
  }
}

void PointClickPublisherPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "topic" << YAML::Value << ui_.topic->text().toStdString();
  emitter << YAML::Key
          << "output_frame"
          << YAML::Value
          << ui_.outputframe->currentText().toStdString();
}

QWidget * PointClickPublisherPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

void PointClickPublisherPlugin::pointClicked(const QPointF & point)
{
  QPointF transformed = canvas_->MapGlCoordToFixedFrame(point);

  std::string output_frame = ui_.outputframe->currentText().toStdString();

  if (target_frame_ != output_frame) {
    swri_transform_util::Transform tf;
    tf2::Vector3 tfPoint(transformed.x(), transformed.y(), 0.0);
    if (GetTransformWithoutWaiting(output_frame, target_frame_, tf)) {
      tfPoint = tf * tfPoint;
    } else {
      std::stringstream error;
      error << "Unable to find transform from " << target_frame_ << " to " << output_frame << ".";
      PrintError(error.str());
      return;
    }
    transformed.setX(tfPoint.x());
    transformed.setY(tfPoint.y());
  }

  std::unique_ptr<geometry_msgs::msg::PointStamped> stamped =
    std::make_unique<geometry_msgs::msg::PointStamped>();
  stamped->header.frame_id = output_frame;
  stamped->header.stamp = Clock()->now();
  stamped->point.x = transformed.x();
  stamped->point.y = transformed.y();
  stamped->point.z = 0.0;

  std::stringstream ss;
  ss << "Point in " << output_frame.c_str() << ": " << transformed.x() << "," << transformed.y();

  // Only publish if this plugin is visible and has a valid topic
  if (!point_publisher_) {
    ss << " (but not publishing since there is no valid topic)";
  } else if (this->Visible()) {
    point_publisher_->publish(*stamped);
  } else {
    ss << " (but not publishing since plugin is hidden)";
  }

  PrintInfo(ss.str());
}

void PointClickPublisherPlugin::SetNode(rclcpp::Node & node)
{
  mapviz::MapvizPlugin::SetNode(node);

  // We override this method so that we can initialize our publisher after
  // our node has been set, ensuring that it's in mapviz's namespace.
  topicChanged(ui_.topic->text());
}

void PointClickPublisherPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void PointClickPublisherPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void PointClickPublisherPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

void PointClickPublisherPlugin::topicEdited()
{
  const QString topic = ui_.topic->text().trimmed();
  ui_.topic->setText(topic);
  // The field also says it was edited when it only loses the focus.
  if (topic != topic_) {
    topicChanged(topic);
  }
}

void PointClickPublisherPlugin::topicChanged(const QString & topic)
{
  topic_ = topic;

  std::stringstream ss;
  ss << "Publishing points to topic: " << topic.toStdString().c_str();
  PrintInfo(ss.str());

  // Publisher() leaves this empty, and reports why, for a name ROS rejects.
  point_publisher_.reset();
  if (!topic.isEmpty()) {
    point_publisher_ = Publisher<geometry_msgs::msg::PointStamped>(
      topic.toStdString(), rclcpp::QoS(1000));
  }
}

void PointClickPublisherPlugin::updateFrames()
{
  std::vector<std::string> frames;
  tf_buf_->_getFrameStrings(frames);

  bool supports_wgs84 = tf_manager_->SupportsTransform(
    swri_transform_util::_local_xy_frame,
    swri_transform_util::_wgs84_frame);

  if (supports_wgs84) {
    frames.push_back(swri_transform_util::_wgs84_frame);
  }

  // Keep the chosen frame in the list even when TF does not know it, so
  // that it stays selected.  It has to be part of the comparison below:
  // otherwise the list never matches TF's frames and is rebuilt every second.
  const QString current_output = ui_.outputframe->currentText();
  QStringList items;
  items.reserve(static_cast<int>(frames.size()) + 1);
  for (const auto & frame : frames) {
    items.append(QString::fromStdString(frame));
  }
  if (!current_output.isEmpty() && !items.contains(current_output)) {
    items.append(current_output);
  }

  if (ui_.outputframe->count() == items.size()) {
    bool changed = false;
    for (int i = 0; i < items.size() && !changed; i++) {
      changed = items[i] != ui_.outputframe->itemText(i);
    }

    if (!changed) {
      return;
    }
  }

  ui_.outputframe->clear();
  // All at once: adding thousands of frames one at a time is slow.
  ui_.outputframe->addItems(items);

  if (!current_output.isEmpty()) {
    ui_.outputframe->setCurrentIndex(ui_.outputframe->findText(current_output));
  }
}
}   // namespace mapviz_plugins
