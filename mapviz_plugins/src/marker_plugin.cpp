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

#include <mapviz_plugins/marker_plugin.hpp>

#include <QBrush>
#include <QByteArray>
#include <QChar>
#include <QCheckBox>
#include <QColor>
#include <QFont>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QPushButton>
#include <QRectF>
#include <QSizeF>
#include <QString>
#include <QTransform>
#include <QVariant>
#include <QWidget>
#include <Qt>
#include <QtGlobal>

#include <algorithm>

// C++ Standard Libraries
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz_plugins/marker_lifetime.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include "swri_math_util/constants.h"
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/utils.hpp>
#include "yaml-cpp/yaml.h"

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::MarkerPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
namespace
{
const char * const kMarkerType = "visualization_msgs/msg/Marker";
const char * const kMarkerArrayType = "visualization_msgs/msg/MarkerArray";

// The most characters of a namespace that the namespace list shows.  Laying
// the list out shapes the whole text of every item, and a namespace can be
// megabytes long: a few such namespaces froze the GUI.
constexpr int kMaxShownNamespaceLength = 100;

QString ShownNamespace(const std::string & ns)
{
  QString shown = QString::fromStdString(ns);
  if (shown.size() > kMaxShownNamespaceLength) {
    int length = kMaxShownNamespaceLength;
    if (shown.at(length - 1).isHighSurrogate()) {
      length--;
    }
    shown.truncate(length);
    shown += QChar(0x2026);  // an ellipsis
  }
  return shown;
}
}  // namespace

MarkerPlugin::MarkerPlugin()
: MapvizPlugin(),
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

  startTimer(1000);
}

void MarkerPlugin::ClearHistory()
{
  RCLCPP_DEBUG(Logger(), "MarkerPlugin::ClearHistory()");
  markers_.clear();
  marker_visible_.clear();
  hidden_namespaces_.clear();
  ui_.nsList->clear();
}

void MarkerPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    kMarkerType,
    kMarkerArrayType,
    qos_);
  if (!topic.empty()) {
    if (topic != topic_) {
      message_type_.clear();  // the new topic's type comes from the topic list
    }
    connectCallback(topic, qos);
  }
}

void MarkerPlugin::TopicEdited()
{
  std::string topic = ui_.topic->text().trimmed().toStdString();
  if (topic != topic_) {
    message_type_.clear();  // a typed-in topic's type is unknown until it is looked up
  }
  connectCallback(topic, qos_);
}

void MarkerPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));

  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = false;
    markers_.clear();
    marker_visible_.clear();
    hidden_namespaces_.clear();
    ui_.nsList->clear();
    has_message_ = false;
    PrintWarning("No messages received");

    marker_sub_.reset();
    marker_array_sub_.reset();

    topic_ = topic;
    qos_ = qos;
  }

  marker_sub_.reset();
  marker_array_sub_.reset();
  if (!topic_.empty()) {
    // ROS 2 does not allow for a simple way to subscribe to a general type of message
    // (i.e. Marker and MarkerArray). That would require a way to de-serialize the data
    // for mapviz to consume (based on message type).
    // Subscribe with message_type_: the advertised type if the topic is advertised, else
    // the saved one (mapviz started before its publisher), which connects when the topic
    // appears like any typed subscription. timerEvent() switches to the advertised type if
    // the saved one turns out to be wrong, and subscribes once the topic is advertised if
    // there is no type yet.
    const std::string advertised = advertisedType();
    if (!advertised.empty()) {
      message_type_ = advertised;
    }
    if (message_type_.empty()) {
      RCLCPP_WARN(
        Logger(),
        "Topic %s is not advertised yet; subscribing once it is.", topic_.c_str());
      return;
    }
    const std::string & topic_type = message_type_;
    if (topic_type == kMarkerType) {
      // Subscribe() delivers each message to handleMarker() on the GUI
      // thread, where plugin state may be touched without locking.
      Subscribe<visualization_msgs::msg::Marker>(
        topic_, qos, marker_sub_,
        [this](visualization_msgs::msg::Marker::ConstSharedPtr marker) {
          handleMarker(marker);
        });
    } else if (topic_type == kMarkerArrayType) {
      Subscribe<visualization_msgs::msg::MarkerArray>(
        topic_, qos, marker_array_sub_,
        [this](visualization_msgs::msg::MarkerArray::ConstSharedPtr markers) {
          handleMarkerArray(markers);
        });
    } else {
      RCLCPP_ERROR(
        Logger(),
        "Unable to subscribe to topic %s (unsupported type %s).",
        topic_.c_str(), topic_type.c_str());
      return;
    }

    RCLCPP_INFO(Logger(), "Subscribing to %s (%s)", topic_.c_str(), topic_type.c_str());
  }
}

std::string MarkerPlugin::advertisedType()
{
  // The Marker or MarkerArray type the topic is published with; empty if nothing publishes
  // it as either. Only publishers count: the topic list also carries the types of
  // subscriptions, including this plugin's own while it waits with a stale saved type,
  // which would hide the type the topic is really published with.
  std::vector<rclcpp::TopicEndpointInfo> publishers;
  try {
    publishers = NodeUnsafe()->get_publishers_info_by_topic(topic_);
  } catch (const std::exception &) {
    return "";  // a name ROS rejects; Subscribe() reports it
  }
  std::string advertised;
  for (const auto & publisher : publishers) {
    const std::string & type = publisher.topic_type();
    if (type != kMarkerType && type != kMarkerArrayType) {
      continue;
    }
    if (type == message_type_) {
      return type;  // published as both types: stay with the current one
    }
    if (advertised.empty()) {
      advertised = type;
    }
  }
  return advertised;
}

void MarkerPlugin::handleMarker(const visualization_msgs::msg::Marker::ConstSharedPtr marker)
{
  processMarker(*marker);
}

void MarkerPlugin::processMarker(const visualization_msgs::msg::Marker & marker)
{
  if (marker.type == visualization_msgs::msg::Marker::ARROW &&
    marker.points.size() == 1)
  {
    // Arrow markers must have either 0 or >1 points; exactly one point is
    // invalid.  If we get one with 1 point, assume it's corrupt and ignore it.
    return;
  }
  if (!has_message_) {
    initialized_ = true;
    has_message_ = true;
  }

  // Note that unlike some plugins, this one does not store nor rely on the
  // source_frame_ member variable.  This one can potentially store many
  // messages with different source frames, so we need to store and transform
  // them individually.

  if (marker.action == visualization_msgs::msg::Marker::ADD) {
    MarkerData & markerData = markers_[std::make_pair(marker.ns, marker.id)];
    markerData.points.clear();    // clear marker points
    markerData.text.clear();    // clear marker text
    markerData.stamp = MessageTime(marker.header.stamp);
    markerData.display_type = marker.type;
    markerData.color = {marker.color.r, marker.color.g, marker.color.b, marker.color.a};
    markerData.scale_x = static_cast<float>(marker.scale.x);
    markerData.scale_y = static_cast<float>(marker.scale.y);
    markerData.scale_z = static_cast<float>(marker.scale.z);
    markerData.transformed = true;
    markerData.source_frame = marker.header.frame_id;

    if (marker_visible_.count(marker.ns) == 0) {
      const bool visible = hidden_namespaces_.erase(marker.ns) == 0;
      marker_visible_[marker.ns] = visible;
      auto * item = new QListWidgetItem(ShownNamespace(marker.ns), ui_.nsList);
      // The namespace itself, which the shown text may only begin, or may
      // not spell at all when it isn't UTF-8.
      item->setData(Qt::UserRole, QByteArray::fromStdString(marker.ns));
      item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
      item->setCheckState(visible ? Qt::Checked : Qt::Unchecked);
    }

    // Since orientation was not implemented, many markers publish
    // invalid all-zero orientations, so we need to check for this
    // and provide a default identity transform.
    tf2::Quaternion orientation(0.0, 0.0, 0.0, 1.0);
    if (marker.pose.orientation.x ||
      marker.pose.orientation.y ||
      marker.pose.orientation.z ||
      marker.pose.orientation.w)
    {
      orientation = tf2::Quaternion(
        marker.pose.orientation.x,
        marker.pose.orientation.y,
        marker.pose.orientation.z,
        marker.pose.orientation.w);
    }

    markerData.local_transform = swri_transform_util::Transform(
      tf2::Transform(
        orientation,
        tf2::Vector3(
          marker.pose.position.x,
          marker.pose.position.y,
          marker.pose.position.z)));

    markerData.points.clear();
    markerData.text = std::string();

    swri_transform_util::Transform transform;
    if (!GetTransform(markerData.source_frame, markerData.stamp, transform)) {
      markerData.transformed = false;
      PrintError("No transform between " + markerData.source_frame + " and " + target_frame_);
    }

    markerData.expire_time = MarkerExpireTime(Now(), marker.lifetime);

    if (markerData.display_type == visualization_msgs::msg::Marker::ARROW) {
      StampedPoint point;
      point.color = markerData.color;
      point.orientation = orientation;

      if (marker.points.empty()) {
        // If the "points" array is empty, the arrow starts at the pose, points
        // along its x axis, and is scale_x long.
        point.point = markerData.local_transform * tf2::Vector3(0.0, 0.0, 0.0);
        point.arrow_point = markerData.local_transform * tf2::Vector3(marker.scale.x, 0.0, 0.0);
      } else {
        // Otherwise the "points" array should have exactly two values, the
        // start and end of the arrow.
        point.point = markerData.local_transform * tf2::Vector3(
          marker.points[0].x,
          marker.points[0].y,
          marker.points[0].z);
        point.arrow_point = markerData.local_transform * tf2::Vector3(
          marker.points[1].x,
          marker.points[1].y,
          marker.points[1].z);
      }

      markerData.points.push_back(point);

      if (!marker.points.empty()) {
        // The point we just pushed back has both the start and end of the
        // arrow, so the point we're pushing here is useless; we use it later
        // only to indicate whether the original message had two points or not.
        markerData.points.emplace_back(StampedPoint());
      }

      transformArrow(markerData, transform);
    } else if (  // NOLINT(readability/braces)
      markerData.display_type == visualization_msgs::msg::Marker::CYLINDER ||
      markerData.display_type == visualization_msgs::msg::Marker::SPHERE ||
      markerData.display_type == visualization_msgs::msg::Marker::TEXT_VIEW_FACING)
    {
      StampedPoint point;
      point.point = tf2::Vector3(0.0, 0.0, 0.0);
      point.orientation = orientation;
      point.transformed_point = transform * (markerData.local_transform * point.point);
      point.transformed_orientation = transform.GetOrientation() * point.orientation;
      point.color = markerData.color;
      markerData.points.push_back(point);
      markerData.text = marker.text;
    } else if (markerData.display_type == visualization_msgs::msg::Marker::CUBE) {
      StampedPoint point;
      point.color = markerData.color;
      point.orientation = orientation;
      point.transformed_orientation = transform.GetOrientation() * orientation;

      point.point = tf2::Vector3(marker.scale.x / 2, marker.scale.y / 2, 0.0);
      point.transformed_point = transform * (markerData.local_transform * point.point);
      markerData.points.push_back(point);

      point.point = tf2::Vector3(-marker.scale.x / 2, marker.scale.y / 2, 0.0);
      point.transformed_point = transform * (markerData.local_transform * point.point);
      markerData.points.push_back(point);

      point.point = tf2::Vector3(-marker.scale.x / 2, -marker.scale.y / 2, 0.0);
      point.transformed_point = transform * (markerData.local_transform * point.point);
      markerData.points.push_back(point);

      point.point = tf2::Vector3(marker.scale.x / 2, -marker.scale.y / 2, 0.0);
      point.transformed_point = transform * (markerData.local_transform * point.point);
      markerData.points.push_back(point);
    } else if (  // NOLINT(readability/braces)
      markerData.display_type == visualization_msgs::msg::Marker::LINE_STRIP ||
      markerData.display_type == visualization_msgs::msg::Marker::LINE_LIST ||
      markerData.display_type == visualization_msgs::msg::Marker::CUBE_LIST ||
      markerData.display_type == visualization_msgs::msg::Marker::SPHERE_LIST ||
      markerData.display_type == visualization_msgs::msg::Marker::POINTS ||
      markerData.display_type == visualization_msgs::msg::Marker::TRIANGLE_LIST)
    {
      StampedPoint point;
      point.orientation = orientation;
      point.transformed_orientation = transform.GetOrientation() * orientation;
      // A cube list is drawn as a square per point, so it keeps the four
      // corners of each, the way a single CUBE does.
      std::vector<tf2::Vector3> corners{tf2::Vector3(0.0, 0.0, 0.0)};
      if (markerData.display_type == visualization_msgs::msg::Marker::CUBE_LIST) {
        const double half_x = marker.scale.x / 2;
        const double half_y = marker.scale.y / 2;
        corners = {
          tf2::Vector3(half_x, half_y, 0.0),
          tf2::Vector3(-half_x, half_y, 0.0),
          tf2::Vector3(-half_x, -half_y, 0.0),
          tf2::Vector3(half_x, -half_y, 0.0)};
      }
      markerData.points.reserve(marker.points.size() * corners.size());
      for (unsigned int i = 0; i < marker.points.size(); i++) {
        if (i < marker.colors.size()) {
          point.color = {
            marker.colors[i].r,
            marker.colors[i].g,
            marker.colors[i].b,
            marker.colors[i].a};
        } else {
          point.color = markerData.color;
        }

        const tf2::Vector3 center(marker.points[i].x, marker.points[i].y, marker.points[i].z);
        for (const tf2::Vector3 & corner : corners) {
          point.point = center + corner;
          point.transformed_point = transform * (markerData.local_transform * point.point);
          markerData.points.push_back(point);
        }
      }
    } else {
      RCLCPP_WARN_ONCE(
        Logger(),
        "Unsupported marker type: %d",
        markerData.display_type);
    }
  } else if (marker.action == visualization_msgs::msg::Marker::DELETE) {
    markers_.erase(std::make_pair(marker.ns, marker.id));
  } else if (marker.action == visualization_msgs::msg::Marker::DELETEALL) {
    markers_.clear();
  }
}

/**
   * Given a MarkerData that represents an arrow and a transform, this function
   * will generate the points involved in drawing the arrow and then transform
   * all of them into the target frame.
   * @param[inout] markerData A marker that represents an arrow.
   * @param[in] transform The tf that should be applied to the arrow's points.
   */
void MarkerPlugin::transformArrow(
  MarkerData & markerData,
  const swri_transform_util::Transform & transform)
{
  // An arrow normally has one point, but processMarker() clears the points
  // before rebuilding them, so one whose rebuild failed partway has none.
  if (markerData.points.empty()) {
    return;
  }
  // The first point in the markerData.points array always represents the
  // base of the arrow.
  StampedPoint & point = markerData.points.front();
  // processMarker() already applied the marker's pose to both ends.
  point.transformed_point = transform * point.point;
  point.transformed_arrow_point = transform * point.arrow_point;

  tf2::Vector3 arrowOffset;
  if (markerData.points.size() == 1) {
    arrowOffset = tf2::Vector3(0.25, 0.0, 0.0);
  } else {
    // If the markerData has two points, that means that the start and end points
    // of the arrow were explicitly specified in the original message.  In this
    // mode, scale_y is the diameter of the arrow's head.
    arrowOffset = tf2::Vector3(0.25 * markerData.scale_y, 0.0, 0.0);
  }

  tf2::Vector3 pointDiff = point.transformed_arrow_point - point.transformed_point;
  double angle = std::atan2(pointDiff.getY(), pointDiff.getX());

  tf2::Quaternion left_q;
  left_q.setRPY(0, 0, M_PI * 0.75 + angle);
  tf2::Transform left_tf(left_q);

  tf2::Quaternion right_q;
  right_q.setRPY(0, 0, -M_PI * 0.75 + angle);
  tf2::Transform right_tf(right_q);

  point.transformed_arrow_left = point.transformed_arrow_point + left_tf * arrowOffset;
  point.transformed_arrow_right = point.transformed_arrow_point + right_tf * arrowOffset;
}

void MarkerPlugin::handleMarkerArray(
  const visualization_msgs::msg::MarkerArray::ConstSharedPtr markers)
{
  for (const auto & marker : markers->markers) {
    processMarker(marker);
  }
}

void MarkerPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void MarkerPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void MarkerPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * MarkerPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);

  return config_widget_;
}

bool MarkerPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();

  return true;
}

void MarkerPlugin::Draw(double /*x*/, double /*y*/, double scale)
{
  // Marker scale is specified in meters (matching RViz), but glLineWidth and
  // glPointSize take pixels.  Convert using the view scale (meters/pixel),
  // clamped to at least one pixel so thin primitives stay visible.  When the
  // user opts into legacy behavior, scale is treated directly as pixels.
  const bool pixel_scale = ui_.usePixelScale->isChecked();
  auto width_in_pixels = [pixel_scale, scale](float size_meters) -> float {
      float pixels = pixel_scale ? size_meters : static_cast<float>(size_meters / scale);
      return std::max(1.0f, pixels);
    };

  ReadNamespaceVisibility();

  rclcpp::Time now = Now();

  auto markerIter = markers_.begin();
  while (markerIter != markers_.end()) {
    MarkerData & marker = markerIter->second;

    if (!(marker.expire_time > now)) {
      markerIter = markers_.erase(markerIter);
      continue;
    }

    if (!marker.transformed) {
      markerIter++;
      continue;
    }

    if (!marker_visible_[markerIter->first.first]) {
      markerIter++;
      continue;
    }

    glColor4f(marker.color.r, marker.color.g, marker.color.b, marker.color.a);

    if (marker.display_type == visualization_msgs::msg::Marker::ARROW) {
      if (marker.points.size() == 1) {
        // If the marker only has one point, use scale_y as the arrow width.
        glLineWidth(DevicePixels(width_in_pixels(marker.scale_y)));
      } else {
        // If the marker has both start and end points explicitly specified, use
        // scale_x as the shaft diameter.
        glLineWidth(DevicePixels(width_in_pixels(marker.scale_x)));
      }
      glBegin(GL_LINES);

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
        glVertex2d(
          point.transformed_arrow_point.getX(),
          point.transformed_arrow_point.getY());
        glVertex2d(
          point.transformed_arrow_point.getX(),
          point.transformed_arrow_point.getY());
        glVertex2d(
          point.transformed_arrow_left.getX(),
          point.transformed_arrow_left.getY());
        glVertex2d(
          point.transformed_arrow_point.getX(),
          point.transformed_arrow_point.getY());
        glVertex2d(
          point.transformed_arrow_right.getX(),
          point.transformed_arrow_right.getY());
      }

      glEnd();
    } else if (marker.display_type == visualization_msgs::msg::Marker::LINE_STRIP) {
      glLineWidth(DevicePixels(width_in_pixels(marker.scale_x)));
      glBegin(GL_LINE_STRIP);

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
      }

      glEnd();
    } else if (marker.display_type == visualization_msgs::msg::Marker::LINE_LIST) {
      glLineWidth(DevicePixels(width_in_pixels(marker.scale_x)));
      glBegin(GL_LINES);

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
      }

      glEnd();
    } else if (marker.display_type == visualization_msgs::msg::Marker::POINTS) {
      glPointSize(DevicePixels(width_in_pixels(marker.scale_x)));
      glBegin(GL_POINTS);

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
      }

      glEnd();
    } else if (marker.display_type == visualization_msgs::msg::Marker::TRIANGLE_LIST) {
      glBegin(GL_TRIANGLES);

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(
          point.transformed_point.getX(),
          point.transformed_point.getY());
      }

      glEnd();
    } else if (  // NOLINT(readability/braces)
      marker.display_type == visualization_msgs::msg::Marker::CYLINDER ||
      marker.display_type == visualization_msgs::msg::Marker::SPHERE ||
      marker.display_type == visualization_msgs::msg::Marker::SPHERE_LIST)
    {
      // Spheres may be specified w/ only one scale value
      if (marker.scale_y < 1e-6f) {
        marker.scale_y = marker.scale_x;
      }

      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glBegin(GL_TRIANGLE_FAN);
        glVertex2d(point.transformed_point.getX(), point.transformed_point.getY());
        for (const tf2::Vector3 & vertex : EllipseOutline(
            point.transformed_point, tf2::getYaw(point.transformed_orientation),
            marker.scale_x, marker.scale_y))
        {
          glVertex2d(vertex.getX(), vertex.getY());
        }
        glEnd();
      }
    } else if (  // NOLINT(readability/braces)
      marker.display_type == visualization_msgs::msg::Marker::CUBE ||
      marker.display_type == visualization_msgs::msg::Marker::CUBE_LIST)
    {
      // Four corners per cube.
      glBegin(GL_QUADS);
      for (const auto & point : marker.points) {
        glColor4f(point.color.r, point.color.g, point.color.b, point.color.a);

        glVertex2d(point.transformed_point.getX(), point.transformed_point.getY());
      }
      glEnd();
    }

    markerIter++;
  }
}

void MarkerPlugin::Paint(QPainter * painter, double /*x*/, double /*y*/, double /*scale*/)
{
  // Most of the marker drawing is done using OpenGL commands, but text labels
  // are rendered using a QPainter.  This is intended primarily as an example
  // of how the QPainter works.
  rclcpp::Time now = Now();

  // We don't want the text to be rotated or scaled, but we do want it to be
  // translated appropriately.  So, we save off the current world transform
  // and reset it; when we actually draw the text, we'll manually translate
  // it to the right place.
  QTransform tf = painter->worldTransform();
  QFont font("Helvetica", 10);
  painter->setFont(font);
  painter->save();
  painter->resetTransform();

  for (auto & markerIter : markers_) {
    MarkerData & marker = markerIter.second;

    if (marker.display_type != visualization_msgs::msg::Marker::TEXT_VIEW_FACING ||
      marker.points.empty() ||
      marker.expire_time <= now ||
      !marker.transformed ||
      !NamespaceVisible(markerIter.first.first))
    {
      continue;
    }

    QPen pen(QBrush(
        QColor::fromRgbF(
          marker.color.r, marker.color.g,
          marker.color.b, marker.color.a)), 1);
    painter->setPen(pen);

    StampedPoint & rosPoint = marker.points.front();
    QPointF point = tf.map(
      QPointF(
        rosPoint.transformed_point.x(),
        rosPoint.transformed_point.y()));

    auto text = QString::fromStdString(marker.text);
    // Get bounding rectangle
    QRectF rect(point, QSizeF(10, 10));
    rect = painter->boundingRect(rect, Qt::AlignHCenter, text);
    painter->drawText(rect, text);
  }

  painter->restore();
}

void MarkerPlugin::ReadNamespaceVisibility()
{
  for (int i = 0; i < ui_.nsList->count(); i++) {
    const QListWidgetItem * item = ui_.nsList->item(i);
    marker_visible_[item->data(Qt::UserRole).toByteArray().toStdString()] =
      item->checkState() == Qt::Checked;
  }
}

bool MarkerPlugin::NamespaceVisible(const std::string & ns) const
{
  auto visible = marker_visible_.find(ns);
  return visible != marker_visible_.end() && visible->second;
}

std::vector<tf2::Vector3> MarkerPlugin::EllipseOutline(
  const tf2::Vector3 & center, double yaw, double diameter_x, double diameter_y)
{
  // Marker scales are diameters, as in RViz.
  const double radius_x = diameter_x / 2.0;
  const double radius_y = diameter_y / 2.0;
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  std::vector<tf2::Vector3> outline;
  for (int32_t i = 0; i <= 360; i += 10) {
    double radians = static_cast<double>(i) * static_cast<double>(swri_math_util::_deg_2_rad);
    double ellipse_x = std::sin(radians) * radius_x;
    double ellipse_y = std::cos(radians) * radius_y;
    outline.emplace_back(
      center.getX() + ellipse_x * cos_yaw - ellipse_y * sin_yaw,
      center.getY() + ellipse_x * sin_yaw + ellipse_y * cos_yaw,
      center.getZ());
  }
  return outline;
}

void MarkerPlugin::Transform()
{
  // Only one missing transform of the markers shown is reported, or the status
  // would switch between them on every frame.  The markers aren't in order, so
  // take the first frame by name.
  std::string missing_frame;
  bool all_transformed = true;
  for (auto & markerIter : markers_) {
    MarkerData & marker = markerIter.second;

    swri_transform_util::Transform transform;
    if (GetTransform(marker.source_frame, marker.stamp, transform)) {
      marker.transformed = true;

      if (marker.display_type == visualization_msgs::msg::Marker::ARROW) {
        // Points for the ARROW marker type are stored a bit differently
        // than other types, so they have their own special transform case.
        transformArrow(marker, transform);
      } else {
        for (auto & point : marker.points) {
          point.transformed_point = transform * (marker.local_transform * point.point);
          point.transformed_orientation = transform.GetOrientation() * point.orientation;
        }
      }
    } else {
      marker.transformed = false;
      if (NamespaceVisible(markerIter.first.first) &&
        (all_transformed || marker.source_frame.compare(missing_frame) < 0))
      {
        missing_frame = marker.source_frame;
        all_transformed = false;
      }
    }
  }

  if (!initialized_) {
    return;
  }
  if (all_transformed) {
    PrintInfo("OK");
  } else {
    PrintError("No transform between " + missing_frame + " and " + target_frame_);
  }
}

void MarkerPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  LoadQosConfig(node, qos_);
  if (const auto value = ReadSetting<bool>(node, "use_pixel_scale")) {
    ui_.usePixelScale->setChecked(*value);
  }
  if (const auto value = ReadSetting<std::string>(node, "message_type")) {
    message_type_ = TrimString(*value);
  }
  if (const auto value = ReadSetting<std::string>(node, "topic")) {
    std::string topic = TrimString(*value);
    ui_.topic->setText(topic.c_str());

    // Not TopicEdited(), which forgets the type of a changed topic.
    connectCallback(topic, qos_);
  }
  // After connectCallback(), which forgets the last topic's namespaces.
  if (const auto value = ReadSetting<std::vector<std::string>>(node, "hidden_namespaces")) {
    hidden_namespaces_ = std::set<std::string>(value->begin(), value->end());
    for (int i = 0; i < ui_.nsList->count(); i++) {
      QListWidgetItem * item = ui_.nsList->item(i);
      const bool hidden =
        hidden_namespaces_.erase(item->data(Qt::UserRole).toByteArray().toStdString()) > 0;
      item->setCheckState(hidden ? Qt::Unchecked : Qt::Checked);
    }
  }
}

void MarkerPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  std::string trimmed = TrimString(ui_.topic->text().toStdString());
  emitter << YAML::Key
          << "topic"
          << YAML::Value
          << trimmed;
  emitter << YAML::Key
          << "use_pixel_scale"
          << YAML::Value
          << ui_.usePixelScale->isChecked();
  if (!message_type_.empty()) {
    emitter << YAML::Key
            << "message_type"
            << YAML::Value
            << message_type_;
  }
  // With the ones from the config whose markers haven't arrived yet.
  std::set<std::string> hidden_namespaces = hidden_namespaces_;
  for (int i = 0; i < ui_.nsList->count(); i++) {
    const QListWidgetItem * item = ui_.nsList->item(i);
    if (item->checkState() != Qt::Checked) {
      hidden_namespaces.insert(item->data(Qt::UserRole).toByteArray().toStdString());
    }
  }
  emitter << YAML::Key << "hidden_namespaces" << YAML::Value << YAML::Flow << YAML::BeginSeq;
  for (const std::string & ns : hidden_namespaces) {
    emitter << ns;
  }
  emitter << YAML::EndSeq;
  SaveQosConfig(emitter, qos_);
}

void MarkerPlugin::timerEvent([[maybe_unused]] QTimerEvent * event)
{
  // A matched publisher means the subscription has the right type. Until one matches, the
  // topic may get advertised (mapviz started first, no saved type) or turn out to be
  // published as the other type than the saved one: resubscribe with the advertised type.
  const bool matched = (marker_sub_ && marker_sub_->get_publisher_count() > 0) ||
    (marker_array_sub_ && marker_array_sub_->get_publisher_count() > 0);
  if (matched || topic_.empty()) {
    return;
  }
  const std::string advertised = advertisedType();
  if (advertised.empty() || advertised == message_type_) {
    return;
  }
  if (!message_type_.empty()) {
    RCLCPP_WARN(
      Logger(), "Topic %s is published as %s, not %s; resubscribing.",
      topic_.c_str(), advertised.c_str(), message_type_.c_str());
  }
  connectCallback(topic_, qos_);
}
}   // namespace mapviz_plugins
