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

#include <mapviz_plugins/attitude_indicator_plugin.hpp>

// QT libraries
#include <QLineEdit>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QRect>
#include <QString>
#include <QWidget>

// C++ standard libraries
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <mapviz/status_label.hpp>
#include <mapviz_plugins/placeable_window_proxy.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <mapviz_plugins/topic_type_watcher.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include "yaml-cpp/yaml.h"

// ROS libraries
#include <rclcpp/rclcpp.hpp>

// Declare plugin
#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(mapviz_plugins::AttitudeIndicatorPlugin, mapviz::MapvizPlugin)

namespace mapviz_plugins
{
namespace
{

void DrawSolidSphere(QOpenGLFunctions_1_1 & gl, double radius, int slices, int stacks)
{
  for (int stack = 0; stack < stacks; ++stack) {
    const double phi0 = M_PI * (static_cast<double>(stack) / stacks - 0.5);
    const double phi1 = M_PI * (static_cast<double>(stack + 1) / stacks - 0.5);
    const double z0 = radius * std::sin(phi0);
    const double z1 = radius * std::sin(phi1);
    const double zr0 = radius * std::cos(phi0);
    const double zr1 = radius * std::cos(phi1);

    gl.glBegin(GL_QUAD_STRIP);
    for (int slice = 0; slice <= slices; ++slice) {
      const double theta = 2.0 * M_PI * static_cast<double>(slice) / slices;
      const double cos_theta = std::cos(theta);
      const double sin_theta = std::sin(theta);

      gl.glNormal3d(cos_theta * zr0 / radius, sin_theta * zr0 / radius, z0 / radius);
      gl.glVertex3d(cos_theta * zr0, sin_theta * zr0, z0);
      gl.glNormal3d(cos_theta * zr1 / radius, sin_theta * zr1 / radius, z1 / radius);
      gl.glVertex3d(cos_theta * zr1, sin_theta * zr1, z1);
    }
    gl.glEnd();
  }
}

void DrawWireSphere(QOpenGLFunctions_1_1 & gl, double radius, int slices, int stacks)
{
  for (int stack = 1; stack < stacks; ++stack) {
    const double phi = M_PI * (static_cast<double>(stack) / stacks - 0.5);
    const double z = radius * std::sin(phi);
    const double zr = radius * std::cos(phi);

    gl.glBegin(GL_LINE_LOOP);
    for (int slice = 0; slice < slices; ++slice) {
      const double theta = 2.0 * M_PI * static_cast<double>(slice) / slices;
      gl.glVertex3d(std::cos(theta) * zr, std::sin(theta) * zr, z);
    }
    gl.glEnd();
  }

  for (int slice = 0; slice < slices; ++slice) {
    const double theta = 2.0 * M_PI * static_cast<double>(slice) / slices;

    gl.glBegin(GL_LINE_STRIP);
    for (int stack = 0; stack <= stacks; ++stack) {
      const double phi = M_PI * (static_cast<double>(stack) / stacks - 0.5);
      const double z = radius * std::sin(phi);
      const double zr = radius * std::cos(phi);
      gl.glVertex3d(std::cos(theta) * zr, std::sin(theta) * zr, z);
    }
    gl.glEnd();
  }
}
}    // namespace

AttitudeIndicatorPlugin::AttitudeIndicatorPlugin()
: MapvizPlugin(),
  config_widget_(new QWidget()),
  topic_(""),
  qos_(rmw_qos_profile_default),
  type_watcher_(SupportedTypes()),
  ui_()
{
  ui_.setupUi(config_widget_);

  roll_ = pitch_ = yaw_ = 0;
  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  placer_.setRect(QRect(0, 0, 100, 100));
  QObject::connect(
    this, SIGNAL(VisibleChanged(bool)),
    &placer_, SLOT(setVisible(bool)));

  QObject::connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  QObject::connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
}

void AttitudeIndicatorPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(),
    SupportedTypes(),
    qos_);

  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void AttitudeIndicatorPlugin::TopicEdited()
{
  // Sanitize the user input before setting it
  std::string topic = ui_.topic->text().trimmed().toStdString();
  connectCallback(topic, qos_);
}

void AttitudeIndicatorPlugin::connectCallback(
  const std::string & topic,
  const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if ((topic != topic_) || !qosEqual(qos, qos_)) {
    initialized_ = true;
    PrintWarning("No messages received");

    odom_sub_.reset();
    imu_sub_.reset();
    pose_sub_.reset();

    topic_ = topic;
    qos_ = qos;
    // Subscribing to one topic under several types fails on some middleware,
    // so subscribe with the one type the topic is published with.
    type_watcher_.Watch(
      topic_, TopicSource(),
      [this](const std::string & type) {SubscribeWithType(type);});
  }
}

std::vector<std::string> AttitudeIndicatorPlugin::SupportedTypes()
{
  return {
    "nav_msgs/msg/Odometry",
    "geometry_msgs/msg/Pose",
    "sensor_msgs/msg/Imu"};
}

void AttitudeIndicatorPlugin::SubscribeWithType(const std::string & type)
{
  // Subscribe() delivers each message to the matching handle*() method on the
  // GUI thread, where plugin state may be touched without locking.
  if (type == "nav_msgs/msg/Odometry") {
    Subscribe<nav_msgs::msg::Odometry>(
      topic_, qos_, odom_sub_,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr odometry) {
        handleOdometry(odometry);
      });
  } else if (type == "geometry_msgs/msg/Pose") {
    Subscribe<geometry_msgs::msg::Pose>(
      topic_, qos_, pose_sub_,
      [this](geometry_msgs::msg::Pose::ConstSharedPtr pose) {
        handlePose(pose);
      });
  } else if (type == "sensor_msgs/msg/Imu") {
    Subscribe<sensor_msgs::msg::Imu>(
      topic_, qos_, imu_sub_,
      [this](sensor_msgs::msg::Imu::ConstSharedPtr imu) {handleImu(imu);});
  }
  RCLCPP_INFO(Logger(), "Subscribing to %s (%s)", topic_.c_str(), type.c_str());
}

void AttitudeIndicatorPlugin::handleOdometry(
  const nav_msgs::msg::Odometry::ConstSharedPtr odometry)
{
  applyAttitudeOrientation(odometry->pose.pose.orientation);
}

void AttitudeIndicatorPlugin::handleImu(const sensor_msgs::msg::Imu::ConstSharedPtr imu)
{
  // The message's definition says to disregard the orientation if this is -1.
  // NaN means the same.
  const double covariance = imu->orientation_covariance[0];
  if (covariance == -1.0 || std::isnan(covariance)) {
    PrintWarning("The IMU doesn't provide an orientation");
    return;
  }
  applyAttitudeOrientation(imu->orientation);
}

void AttitudeIndicatorPlugin::handlePose(const geometry_msgs::msg::Pose::ConstSharedPtr pose)
{
  applyAttitudeOrientation(pose->orientation);
}

void AttitudeIndicatorPlugin::applyAttitudeOrientation(
  const geometry_msgs::msg::Quaternion & orientation)
{
  tf2::Quaternion attitude_orientation(
    orientation.x,
    orientation.y,
    orientation.z,
    orientation.w);

  // An orientation that was never set is all zeros.  Its angles, like those of
  // one with a NaN, would be NaN.
  const double length2 = attitude_orientation.length2();
  if (!std::isfinite(length2) || length2 < 1.0e-6) {
    PrintWarning("Ignored an invalid orientation");
    return;
  }
  PrintInfo("OK!");

  tf2::Matrix3x3 m(attitude_orientation);
  m.getRPY(roll_, pitch_, yaw_);
  roll_ = roll_ * (180.0 / M_PI);
  pitch_ = pitch_ * (180.0 / M_PI);
  yaw_ = yaw_ * (180.0 / M_PI);

  canvas_->update();
}

void AttitudeIndicatorPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void AttitudeIndicatorPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void AttitudeIndicatorPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

QWidget * AttitudeIndicatorPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);
  return config_widget_;
}

bool AttitudeIndicatorPlugin::Initialize(QOpenGLWidget * canvas)
{
  initialized_ = true;
  canvas_ = canvas;
  canvas->makeCurrent();
  initializeOpenGLFunctions();
  canvas->doneCurrent();
  placer_.setContainer(canvas_);
  startTimer(50);
  return true;
}

void AttitudeIndicatorPlugin::Shutdown()
{
  placer_.setContainer(nullptr);
}

void AttitudeIndicatorPlugin::timerEvent([[maybe_unused]] QTimerEvent * event)
{
  canvas_->update();
}

void AttitudeIndicatorPlugin::drawBall()
{
  GLdouble eqn[4] = {0.0, 0.0, 1.0, 0.0};
  GLdouble eqn2[4] = {0.0, 0.0, -1.0, 0.0};
  GLdouble eqn4[4] = {0.0, 0.0, 1.0, 0.05};
  GLdouble eqn3[4] = {0.0, 0.0, -1.0, 0.05};

  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);

  glPushMatrix();

  glColor3f(0.392156863f, 0.584313725f, 0.929411765f);
  glRotated(90.0 + pitch_, 1.0, 0.0, 0.0);

  glRotated(roll_, 0.0, 1.0, 0.0);
  glRotated(yaw_, 0.0, 0.0, 1.0);
  glClipPlane(GL_CLIP_PLANE1, eqn2);
  glEnable(GL_CLIP_PLANE1);
  DrawSolidSphere(*this, .8, 20, 16);
  glDisable(GL_CLIP_PLANE1);
  glPopMatrix();

  glPushMatrix();

  glLineWidth(DevicePixels(2));
  glColor3f(1.0f, 1.0f, 1.0f);
  glRotated(90.0 + pitch_, 1.0, 0.0, 0.0);
  glRotated(roll_, 0.0, 1.0, 0.0);
  glRotated(yaw_, 0.0, 0.0, 1.0);
  glClipPlane(GL_CLIP_PLANE3, eqn4);
  glClipPlane(GL_CLIP_PLANE2, eqn3);
  glEnable(GL_CLIP_PLANE2);
  glEnable(GL_CLIP_PLANE3);
  DrawWireSphere(*this, .801, 10, 16);
  glDisable(GL_CLIP_PLANE2);
  glDisable(GL_CLIP_PLANE3);
  glPopMatrix();

  glPushMatrix();
  glColor3f(0.62745098f, 0.321568627f, 0.176470588f);
  glRotated(90.0 + pitch_, 1.0, 0.0, 0.0);
  glRotated(roll_, 0.0, 1.0, 0.0);
  glRotated(yaw_, 0.0, 0.0, 1.0);
  glClipPlane(GL_CLIP_PLANE0, eqn);
  glEnable(GL_CLIP_PLANE0);
  DrawSolidSphere(*this, .8, 20, 16);
  glDisable(GL_CLIP_PLANE0);
  glPopMatrix();
  glDisable(GL_DEPTH_TEST);
}

void AttitudeIndicatorPlugin::Draw(double /*x*/, double /*y*/, double /*scale*/)
{
  glPushAttrib(GL_ALL_ATTRIB_BITS);
  glMatrixMode(GL_PROJECTION);
  glPushMatrix();
  glLoadIdentity();
  glOrtho(0, canvas_->width(), canvas_->height(), 0, -1.0f, 1.0f);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glLoadIdentity();
  // Setup coordinate system so that we have a [-1,1]x[1,1] cube on
  // the screen.
  QRect rect = placer_.rect();
  double s_x = rect.width() / 2.0;
  double s_y = -rect.height() / 2.0;
  double t_x = rect.right() - s_x;
  double t_y = rect.top() - s_y;

  double m[16] = {
    s_x, 0, 0, 0,
    0, s_y, 0, 0,
    0, 0, 1.0, 0,
    t_x, t_y, 0, 1.0};
  glMultMatrixd(m);

  // Placed in a separate function so that we don't forget to pop the
  // GL state back.

  drawBackground();
  drawBall();

  drawPanel();

  glPopMatrix();
  glMatrixMode(GL_PROJECTION);
  glPopMatrix();
  glMatrixMode(GL_MODELVIEW);
  glPopAttrib();
}

void AttitudeIndicatorPlugin::drawBackground()
{
  glBegin(GL_TRIANGLES);
  glColor4f(0.0f, 0.0f, 0.0f, 1.0f);

  glVertex2d(-1.0, -1.0);
  glVertex2d(-1.0, 1.0);
  glVertex2d(1.0, 1.0);

  glVertex2d(-1.0, -1.0);
  glVertex2d(1.0, 1.0);
  glVertex2d(1.0, -1.0);

  glEnd();
}

void AttitudeIndicatorPlugin::drawPanel()
{
  glLineWidth(DevicePixels(2));

  glBegin(GL_LINE_STRIP);
  glColor4f(1.0f, 1.0f, 1.0f, 1.0f);

  glVertex2d(-0.9, 0.0);
  glVertex2d(-0.2, 0.0);

  int divisions = 20;
  for (int i = 1; i < divisions; i++) {
    glVertex2d(
      -0.2 * std::cos(M_PI * i / divisions),
      -0.2 * std::sin(M_PI * i / divisions));
  }

  glVertex2f(0.2, 0.0);
  glVertex2f(0.9, 0.0);
  glEnd();

  glBegin(GL_LINES);
  glVertex2f(0.0, -0.2f);
  glVertex2f(0.0, -0.9f);
  glEnd();
}

void AttitudeIndicatorPlugin::LoadConfig(const YAML::Node & node, const std::string & /*path*/)
{
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);

  if (const auto topic = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(topic->c_str());
  }

  QRect current = placer_.rect();
  int x = current.x();
  int y = current.y();
  int width = current.width();
  int height = current.height();

  if (const auto value = ReadSetting<int>(node, "x")) {
    x = *value;
  }

  if (const auto value = ReadSetting<int>(node, "y")) {
    y = *value;
  }

  if (const auto value = ReadSetting<int>(node, "width")) {
    width = *value;
  }

  if (const auto value = ReadSetting<int>(node, "height")) {
    height = *value;
  }

  const QRect position = PlaceableWindowProxy::RectFromConfig(x, y, width, height);
  if (position.x() != x || position.y() != y || position.width() != width ||
    position.height() != height)
  {
    PrintWarning(
      "The config's x, y, width and height (" + std::to_string(x) + ", " + std::to_string(y) +
      ", " + std::to_string(width) + ", " + std::to_string(height) +
      ") are out of range; using (" + std::to_string(position.x()) + ", " +
      std::to_string(position.y()) + ", " + std::to_string(position.width()) + ", " +
      std::to_string(position.height()) + ").");
  }
  placer_.setRect(position);

  connectCallback(ui_.topic->text().trimmed().toStdString(), qos);
}

void AttitudeIndicatorPlugin::SaveConfig(YAML::Emitter & emitter, const std::string & /*path*/)
{
  emitter << YAML::Key << "topic" << YAML::Value << ui_.topic->text().toStdString();

  QRect position = placer_.rect();

  emitter << YAML::Key << "x" << YAML::Value << position.x();
  emitter << YAML::Key << "y" << YAML::Value << position.y();
  emitter << YAML::Key << "width" << YAML::Value << position.width();
  emitter << YAML::Key << "height" << YAML::Value << position.height();

  SaveQosConfig(emitter, qos_);
}
}   // namespace mapviz_plugins
