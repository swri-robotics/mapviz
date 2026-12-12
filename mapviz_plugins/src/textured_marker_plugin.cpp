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

#include <mapviz_plugins/textured_marker_plugin.hpp>

// QT libraries
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QSlider>
#include <QString>

// C++ standard libraries
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mapviz_plugins/topic_select.hpp>

// ROS libraries
#include <mapviz/status_label.hpp>
#include <mapviz/topic_source.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

using namespace std::chrono_literals;

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::TexturedMarkerPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
TexturedMarkerPlugin::TexturedMarkerPlugin()
: MapvizPlugin(),
  alphaVal_(1.0f),
  ui_(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  has_message_(false)
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  QObject::connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  QObject::connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
  QObject::connect(ui_.clear, SIGNAL(clicked()), this, SLOT(ClearHistory()));
  QObject::connect(ui_.alphaSlide, SIGNAL(valueChanged(int)), this, SLOT(SetAlphaLevel(int)));
}

void TexturedMarkerPlugin::ClearHistory()
{
  RCLCPP_DEBUG(Logger(), "TexturedMarkerPlugin::ClearHistory()");
  ClearMarkers();
}

// TODO(P. J. Reed) could instead use the value() function on alphaSlide when needed,
//   assuming value is always good
// Modify min and max values by adjusting textured_marker_config.ui
void TexturedMarkerPlugin::SetAlphaLevel(int alpha)
{
  int max = ui_.alphaSlide->maximum();
  int min = ui_.alphaSlide->minimum();

  if (max < 1 ||
    min < 0 ||
    alpha > max ||
    alpha < min)    // ignore negative min and max
  {
    alphaVal_ = 1.0f;
    PrintWarning("Invalid alpha input");
  } else {
    // Ex. convert int in range 0-100 to float in range 0-1
    alphaVal_ = (static_cast<float>(alpha) / max);
    RCLCPP_INFO(Logger(), "Adjusting alpha value to: %f", alphaVal_);
  }
}

void TexturedMarkerPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    "marti_visualization_msgs/msg/TexturedMarker",
    "marti_visualization_msgs/msg/TexturedMarkerArray",
    qos_);

  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void TexturedMarkerPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void TexturedMarkerPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));

  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    ClearMarkers();
    has_message_ = false;
    PrintWarning("No messages received");

    marker_sub_.reset();
    marker_arr_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    if (!topic.empty()) {
      auto known_topics = TopicSource().topics();
      if (known_topics.count(topic_) > 0) {
        rclcpp::QoS topic_qos(rclcpp::QoSInitialization::from_rmw(qos_));
        std::string topic_type = known_topics[topic_][0];
        if (topic_type == "marti_visualization_msgs/msg/TexturedMarkerArray") {
          // Subscribe() delivers each message to ProcessMarker() on the GUI
          // thread, which is required because ProcessMarker() generates GL
          // textures that may only be created on the GUI thread.
          Subscribe<marti_visualization_msgs::msg::TexturedMarkerArray>(
            topic_, qos, marker_arr_sub_,
            [this](marti_visualization_msgs::msg::TexturedMarkerArray::ConstSharedPtr markers) {
              for (const auto & marker : markers->markers) {
                ProcessMarker(marker);
              }
            });
          RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
        } else if (topic_type == "marti_visualization_msgs/msg/TexturedMarker") {
          Subscribe<marti_visualization_msgs::msg::TexturedMarker>(
            topic_, qos, marker_sub_,
            [this](marti_visualization_msgs::msg::TexturedMarker::ConstSharedPtr marker) {
              ProcessMarker(*marker);
            });
          RCLCPP_INFO(Logger(), "Subscribing to %s", topic_.c_str());
        } else {
          RCLCPP_ERROR(
            Logger(),
            "Unable to subscribe to topic %s (unsupported type %s).",
            topic_.c_str(), topic_type.c_str());
        }
      } else {
        RCLCPP_ERROR(
          Logger(),
          "Unable to subscribe to topic %s, (does not exist).", topic_.c_str());
      }
    }
  }
}

void TexturedMarkerPlugin::ProcessMarker(const marti_visualization_msgs::msg::TexturedMarker marker)
{
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // Note that unlike some plugins, this one does not store nor rely on the
  // source_frame_ member variable.  This one can potentially store many
  // messages with different source frames, so we need to store and transform
  // them individually.

  if (marker.action == marti_visualization_msgs::msg::TexturedMarker::ADD) {
    MarkerData & markerData = markers_[marker.ns][marker.id];
    markerData.stamp = marker.header.stamp;

    markerData.transformed = true;
    markerData.alpha_ = marker.alpha;
    markerData.source_frame_ = marker.header.frame_id;

    swri_transform_util::Transform transform;
    if (!GetTransform(markerData.source_frame_, marker.header.stamp, transform)) {
      markerData.transformed = false;
      PrintError("No transform between " + markerData.source_frame_ + " and " + target_frame_);
    }

    // Handle lifetime parameter
    rclcpp::Duration lifetime = marker.lifetime;
    if (lifetime.seconds() == 0 && lifetime.nanoseconds() == 0) {
      // In the clock Draw() compares it with; times from different clocks
      // can't be compared.
      markerData.expire_time = rclcpp::Time(
        rclcpp::Time::max().nanoseconds(), Clock()->get_clock_type());
    } else {
      // Temporarily add 5 seconds to fix some existing markers.
      markerData.expire_time = Now() + lifetime + rclcpp::Duration(5s);
    }

    tf2::Transform offset(
      tf2::Quaternion(
        marker.pose.orientation.x,
        marker.pose.orientation.y,
        marker.pose.orientation.z,
        marker.pose.orientation.w),
      tf2::Vector3(
        marker.pose.position.x,
        marker.pose.position.y,
        marker.pose.position.z));

    double right = marker.image.width * marker.resolution / 2.0;
    double left = -right;
    double top = marker.image.height * marker.resolution / 2.0;
    double bottom = -top;

    tf2::Vector3 top_left(left, top, 0);
    tf2::Vector3 top_right(right, top, 0);
    tf2::Vector3 bottom_left(left, bottom, 0);
    tf2::Vector3 bottom_right(right, bottom, 0);

    top_left = offset * top_left;
    top_right = offset * top_right;
    bottom_left = offset * bottom_left;
    bottom_right = offset * bottom_right;

    markerData.quad_.clear();
    markerData.quad_.push_back(top_left);
    markerData.quad_.push_back(top_right);
    markerData.quad_.push_back(bottom_right);

    markerData.quad_.push_back(top_left);
    markerData.quad_.push_back(bottom_right);
    markerData.quad_.push_back(bottom_left);

    markerData.transformed_quad_.clear();
    for (size_t i = 0; i < markerData.quad_.size(); i++) {
      markerData.transformed_quad_.push_back(transform * markerData.quad_[i]);
    }

    int32_t max_dimension = std::max(marker.image.height, marker.image.width);
    int32_t new_size = 1;
    while (new_size < max_dimension) {
      new_size = new_size << 1;
    }

    size_t bpp = 0;
    if (marker.image.encoding == sensor_msgs::image_encodings::BGRA8) {
      bpp = 4;
    } else if (marker.image.encoding == sensor_msgs::image_encodings::BGR8) {
      bpp = 3;
    } else if (marker.image.encoding == sensor_msgs::image_encodings::MONO8) {
      bpp = 1;
    } else {
      RCLCPP_WARN(Logger(), "Unsupported encoding: %s", marker.image.encoding.c_str());
    }

    size_t expected = marker.image.height * marker.image.width * bpp;
    if (bpp != 0 && marker.image.data.size() < expected) {
      RCLCPP_ERROR(
        Logger(),
        "TexturedMarker image had expected data size %li but only got %li. Dropping message.",
        expected,
        marker.image.data.size());
      return;
    }

    if (new_size != markerData.texture_size_ || markerData.encoding_ != marker.image.encoding) {
      // Draw() makes a new texture of the new size.
      ReleaseTexture(markerData);
      markerData.texture_size_ = new_size;
      markerData.encoding_ = marker.image.encoding;
      markerData.texture_.assign(
        static_cast<size_t>(markerData.texture_size_) *
        static_cast<size_t>(markerData.texture_size_) * bpp, 0);
    }

    // Copy the image into the top left of the square, power of two texture.
    // OpenGL needs the canvas's context, which only Draw() has, so this only
    // fills in the pixels and leaves uploading them to Draw().
    if (bpp != 0) {
      const size_t row_bytes = marker.image.width * bpp;
      for (size_t row = 0; row < marker.image.height; row++) {
        std::copy_n(
          marker.image.data.begin() + static_cast<std::ptrdiff_t>(row * row_bytes),
          row_bytes,
          markerData.texture_.begin() +
          static_cast<std::ptrdiff_t>(row * static_cast<size_t>(markerData.texture_size_) * bpp));
      }
      markerData.texture_dirty_ = true;
    }

    markerData.texture_x_ = static_cast<float>(marker.image.width) /
      static_cast<float>(markerData.texture_size_);
    markerData.texture_y_ = static_cast<float>(marker.image.height) /
      static_cast<float>(markerData.texture_size_);
  } else {
    auto ns = markers_.find(marker.ns);
    if (ns != markers_.end()) {
      auto erased = ns->second.find(marker.id);
      if (erased != ns->second.end()) {
        ReleaseTexture(erased->second);
        ns->second.erase(erased);
      }
    }
  }
}

void TexturedMarkerPlugin::ReleaseTexture(MarkerData & marker)
{
  if (marker.texture_id_ != -1) {
    textures_to_delete_.push_back(static_cast<GLuint>(marker.texture_id_));
    marker.texture_id_ = -1;
  }
}

void TexturedMarkerPlugin::ClearMarkers()
{
  for (auto & ns : markers_) {
    for (auto & marker : ns.second) {
      ReleaseTexture(marker.second);
    }
  }
  markers_.clear();
}

void TexturedMarkerPlugin::RemoveExpiredMarkers(const rclcpp::Time & now)
{
  for (auto & ns : markers_) {
    for (auto marker = ns.second.begin(); marker != ns.second.end(); ) {
      if (marker->second.expire_time > now) {
        ++marker;
      } else {
        ReleaseTexture(marker->second);
        marker = ns.second.erase(marker);
      }
    }
  }
}

void TexturedMarkerPlugin::DeleteReleasedTextures()
{
  if (!textures_to_delete_.empty()) {
    glDeleteTextures(static_cast<GLsizei>(textures_to_delete_.size()), textures_to_delete_.data());
    textures_to_delete_.clear();
  }
}

void TexturedMarkerPlugin::UploadTexture(MarkerData & marker)
{
  GLenum format = GL_LUMINANCE;
  GLint internal_format = GL_LUMINANCE;
  if (marker.encoding_ == sensor_msgs::image_encodings::BGRA8) {
    format = GL_BGRA;
    internal_format = GL_RGBA;
  } else if (marker.encoding_ == sensor_msgs::image_encodings::BGR8) {
    format = GL_BGR;
    internal_format = GL_RGB;
  }

  if (marker.texture_id_ == -1) {
    GLuint id = 0;
    glGenTextures(1, &id);
    marker.texture_id_ = static_cast<int32_t>(id);
  }

  glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(marker.texture_id_));
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);

  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glTexEnvf(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);

  glTexImage2D(
    GL_TEXTURE_2D,
    0,
    internal_format,
    marker.texture_size_,
    marker.texture_size_,
    0,
    format,
    GL_UNSIGNED_BYTE,
    marker.texture_.data());

  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  glBindTexture(GL_TEXTURE_2D, 0);
  marker.texture_dirty_ = false;
}

void TexturedMarkerPlugin::Shutdown()
{
  // The canvas removes a display through here while its context is still
  // around, which is the last chance to free the display's textures.
  ClearMarkers();
  if (canvas_ != nullptr && !textures_to_delete_.empty()) {
    canvas_->makeCurrent();
    DeleteReleasedTextures();
    canvas_->doneCurrent();
  }
}

void TexturedMarkerPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void TexturedMarkerPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void TexturedMarkerPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * TexturedMarkerPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool TexturedMarkerPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  return true;
}

void TexturedMarkerPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  RemoveExpiredMarkers(Now());
  // Draw() runs with the canvas's context current, so textures are made and
  // freed here rather than when markers arrive.
  DeleteReleasedTextures();

  float alphaVal = alphaVal_;   // Set all markers to same alpha value

  std::map<std::string, std::map<int, MarkerData>>::iterator nsIter;
  for (nsIter = markers_.begin(); nsIter != markers_.end(); ++nsIter) {
    std::map<int, MarkerData>::iterator markerIter;
    for (markerIter = nsIter->second.begin(); markerIter != nsIter->second.end(); ++markerIter) {
      MarkerData & marker = markerIter->second;
      marker.alpha_ = alphaVal;   // Update current marker's alpha value

      if (marker.texture_dirty_) {
        UploadTexture(marker);
      }

      if (marker.transformed && marker.texture_id_ != -1) {
        glEnable(GL_TEXTURE_2D);

        glBindTexture(GL_TEXTURE_2D, static_cast<GLuint>(marker.texture_id_));

        glBegin(GL_TRIANGLES);

        glColor4f(1.0f, 1.0f, 1.0f, marker.alpha_);

        double marker_x = marker.texture_x_;
        double marker_y = marker.texture_y_;

        glTexCoord2d(0, 0); glVertex2d(
          marker.transformed_quad_[0].x(), marker.transformed_quad_[0].y());
        glTexCoord2d(marker_x, 0); glVertex2d(
          marker.transformed_quad_[1].x(), marker.transformed_quad_[1].y());
        glTexCoord2d(marker_x, marker_y); glVertex2d(
          marker.transformed_quad_[2].x(), marker.transformed_quad_[2].y());

        glTexCoord2d(0, 0); glVertex2d(
          marker.transformed_quad_[3].x(), marker.transformed_quad_[3].y());
        glTexCoord2d(marker_x, marker_y); glVertex2d(
          marker.transformed_quad_[4].x(), marker.transformed_quad_[4].y());
        glTexCoord2d(0, marker_y); glVertex2d(
          marker.transformed_quad_[5].x(), marker.transformed_quad_[5].y());

        glEnd();

        glBindTexture(GL_TEXTURE_2D, 0);

        glDisable(GL_TEXTURE_2D);

        PrintInfo("OK");
      }
    }
  }
}

void TexturedMarkerPlugin::Transform()
{
  std::map<std::string, std::map<int, MarkerData>>::iterator nsIter;
  for (nsIter = markers_.begin(); nsIter != markers_.end(); ++nsIter) {
    std::map<int, MarkerData>::iterator markerIter;
    for (markerIter = nsIter->second.begin(); markerIter != nsIter->second.end(); ++markerIter) {
      swri_transform_util::Transform transform;
      if (GetTransform(markerIter->second.source_frame_, markerIter->second.stamp, transform)) {
        markerIter->second.transformed_quad_.clear();
        for (size_t i = 0; i < markerIter->second.quad_.size(); i++) {
          markerIter->second.transformed_quad_.push_back(transform * markerIter->second.quad_[i]);
        }
      }
    }
  }
}

void TexturedMarkerPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  if (node["topic"]) {
    std::string topic = TrimString(node["topic"].as<std::string>());
    ui_.topic->setText(topic.c_str());
  }

  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);
}

void TexturedMarkerPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  std::string topic = TrimString(ui_.topic->text().toStdString());
  emitter << YAML::Key << "topic" << YAML::Value << topic;

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
