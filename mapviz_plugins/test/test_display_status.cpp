// *****************************************************************************
//
// Copyright (c) 2026, Southwest Research Institute® (SwRI®)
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

#include <gtest/gtest.h>
#include <QApplication>
#include <QImage>
#include <QOpenGLWidget>
#include <QPainter>
#include <QString>
#include <QTemporaryDir>
#include <Qt>
#include <yaml-cpp/yaml.h>

#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz_plugins/attitude_indicator_plugin.hpp>
#include <mapviz_plugins/draw_polygon_plugin.hpp>
#include <mapviz_plugins/grid_plugin.hpp>
#include <mapviz_plugins/robot_image_plugin.hpp>
#include <mapviz_plugins/speedometer_plugin.hpp>
#include <mapviz_plugins/tf_frame_plugin.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>

namespace
{
rclcpp::Node::SharedPtr g_node;

/// Stands in for the map canvas, which displays ask to repaint.  It is never
/// shown, so no OpenGL context is needed.
std::unique_ptr<QOpenGLWidget> g_canvas;

/// A display that records its status, with a canvas and a transform buffer of
/// its own.  Mapviz provides those through Initialize(), which also needs an
/// OpenGL context.
template<typename PluginT>
class WithStatus : public PluginT
{
public:
  WithStatus()
  {
    this->SetNode(*g_node);
    // Qualified, because some plugins declare a canvas_ of their own.
    this->mapviz::MapvizPlugin::canvas_ = g_canvas.get();
    this->tf_buf_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    this->tf_manager_ =
      std::make_shared<swri_transform_util::TransformManager>(g_node, this->tf_buf_);
    this->SetUseLatestTransforms(true);
  }

  void Load(const std::string & yaml) {this->LoadConfigPlugin(YAML::Load(yaml), "");}

  /// Places "odom" in "map".
  void AddOdom()
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "odom";
    transform.transform.rotation.w = 1.0;
    this->tf_buf_->setTransform(transform, "test", true);
  }

  void PrintError(const std::string & message) override
  {
    status = message;
    PluginT::PrintError(message);
  }

  void PrintInfo(const std::string & message) override
  {
    status = message;
    PluginT::PrintInfo(message);
  }

  void PrintWarning(const std::string & message) override
  {
    status = message;
    PluginT::PrintWarning(message);
  }

  // As the canvas does before and while drawing each frame.
  using PluginT::Draw;
  using PluginT::Transform;

  /// The last status shown, or an empty string for none.
  std::string status;
};
}  // namespace

namespace mapviz_plugins
{
class DisplayStatusTest : public ::testing::Test
{
protected:
  template<typename PluginT>
  static void ReceiveOdometry(PluginT & plugin)
  {
    auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
    odometry->pose.pose.orientation.w = 1.0;
    plugin.handleOdometry(odometry);
  }

  static void OnTimer(TfFramePlugin & plugin) {plugin.TimerCallback();}
};
}  // namespace mapviz_plugins

using mapviz_plugins::DisplayStatusTest;

TEST_F(DisplayStatusTest, GridReportsAMissingTransform)
{
  WithStatus<mapviz_plugins::GridPlugin> plugin;
  plugin.SetTargetFrame("map");
  EXPECT_EQ("", plugin.status) << "it has no frame yet";

  plugin.Load("frame: odom");
  plugin.Transform();
  EXPECT_EQ("No transform between odom and map", plugin.status);

  plugin.status.clear();
  plugin.AddOdom();
  plugin.Transform();
  EXPECT_EQ("", plugin.status);
}

TEST_F(DisplayStatusTest, DrawPolygonReportsAMissingTransform)
{
  WithStatus<mapviz_plugins::DrawPolygonPlugin> plugin;
  plugin.SetTargetFrame("map");
  plugin.Draw(0.0, 0.0, 1.0);
  EXPECT_EQ("No frame selected", plugin.status);

  plugin.Load("frame: odom");
  plugin.Draw(0.0, 0.0, 1.0);
  EXPECT_EQ("No transform between odom and map", plugin.status);
}

TEST_F(DisplayStatusTest, TfFrameReportsALostTransform)
{
  WithStatus<mapviz_plugins::TfFramePlugin> plugin;
  plugin.SetTargetFrame("map");
  OnTimer(plugin);
  EXPECT_EQ("", plugin.status) << "it has no frame yet";

  plugin.Load("frame: odom");
  EXPECT_EQ("Waiting for transform", plugin.status);
  plugin.AddOdom();
  OnTimer(plugin);
  EXPECT_EQ("Waiting for transform", plugin.status) << "Draw() shows that it is OK";

  // It kept its last status.
  plugin.SetTargetFrame("nowhere");
  OnTimer(plugin);
  EXPECT_EQ("No transform between odom and nowhere", plugin.status);
}

TEST_F(DisplayStatusTest, RobotImageKeepsShowingThatItsImageDidNotLoad)
{
  const QTemporaryDir folder;
  const std::string good = folder.filePath("robot.png").toStdString();
  const std::string missing = folder.filePath("missing.png").toStdString();
  QImage image(4, 4, QImage::Format_RGB32);
  image.fill(Qt::red);
  ASSERT_TRUE(image.save(QString::fromStdString(good)));

  WithStatus<mapviz_plugins::RobotImagePlugin> plugin;
  plugin.SetTargetFrame("map");
  EXPECT_EQ("", plugin.status) << "it has no frame yet";

  // "Waiting for transform" replaced it, and stayed once there was one.
  plugin.Load("{frame: odom, image: " + missing + "}");
  EXPECT_EQ("Failed to load image", plugin.status);
  plugin.Transform();
  EXPECT_EQ("Failed to load image", plugin.status);
  plugin.AddOdom();
  plugin.Transform();
  EXPECT_EQ("Failed to load image", plugin.status);

  plugin.Load("{image: " + good + "}");
  EXPECT_EQ("Waiting for transform", plugin.status);
  plugin.Transform();
  EXPECT_EQ("OK", plugin.status);
  plugin.SetTargetFrame("nowhere");
  EXPECT_EQ("No transform between odom and nowhere", plugin.status);

  // The last image that loaded is still drawn, but this isn't OK.
  plugin.SetTargetFrame("map");
  plugin.Load("{image: " + missing + "}");
  plugin.Transform();
  EXPECT_EQ("Failed to load image", plugin.status);

  plugin.Load("{image: ''}");
  plugin.Transform();
  EXPECT_EQ("No image selected", plugin.status);
}

TEST_F(DisplayStatusTest, SpeedometerKeepsShowingAnInvalidTopic)
{
  WithStatus<mapviz_plugins::SpeedometerPlugin> plugin;
  plugin.Load("topic: not a topic");
  EXPECT_EQ(0u, plugin.status.rfind("Invalid topic name", 0)) << plugin.status;

  // Painting replaced it with "No messages received".
  QImage image(300, 300, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    plugin.PaintPlugin(&painter, 0.0, 0.0, 1.0);
  }
  EXPECT_EQ(0u, plugin.status.rfind("Invalid topic name", 0)) << plugin.status;

  plugin.Load("topic: /display_status_test/odometry");
  EXPECT_EQ("No messages received", plugin.status);
  ReceiveOdometry(plugin);
  EXPECT_EQ("OK", plugin.status);
}

TEST_F(DisplayStatusTest, AttitudeIndicatorIsOkOnceItHasAMessage)
{
  // Drawing it said "OK!", even without a topic.
  WithStatus<mapviz_plugins::AttitudeIndicatorPlugin> plugin;
  plugin.Load("topic: /display_status_test/attitude");
  EXPECT_EQ("No messages received", plugin.status);
  ReceiveOdometry(plugin);
  EXPECT_EQ("OK!", plugin.status);
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_display_status");
  g_canvas = std::make_unique<QOpenGLWidget>();

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  g_canvas.reset();
  g_node.reset();
  rclcpp::shutdown();
  return result;
}
