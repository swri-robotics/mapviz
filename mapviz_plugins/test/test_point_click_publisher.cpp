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


#include <gtest/gtest.h>
#include <QAbstractItemModel>
#include <QApplication>
#include <QComboBox>
#include <QObject>
#include <QString>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz_plugins/point_click_publisher_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
#include "yaml-cpp/yaml.h"
#include "ui_point_click_publisher_config.h"  // NOLINT(build/include_subdir)

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

namespace mapviz_plugins
{
class PointClickPublisherPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Mapviz hands over its TF buffer through Initialize(), which also needs
    // an OpenGL context, so set it directly.
    buffer_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    plugin_.tf_buf_ = buffer_;
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, buffer_);
    AddFrame("map", "odom");
    AddFrame("odom", "base_link");
  }

  void AddFrame(const std::string & parent, const std::string & child)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.rotation.w = 1.0;
    buffer_->setTransform(transform, "test", true);
  }

  void ChooseOutputFrame(const std::string & frame)
  {
    YAML::Node config;
    config["output_frame"] = frame;
    plugin_.LoadConfig(config, "");
  }

  void UpdateFrames() {plugin_.updateFrames();}

  QComboBox * OutputFrame() {return plugin_.ui_.outputframe;}

  /// The frames listed, in order.
  std::vector<std::string> Items()
  {
    std::vector<std::string> items;
    for (int i = 0; i < OutputFrame()->count(); i++) {
      items.push_back(OutputFrame()->itemText(i).toStdString());
    }
    return items;
  }

  /// The frames listed, sorted: TF decides the order of its frames.
  std::vector<std::string> SortedItems()
  {
    std::vector<std::string> items = Items();
    std::sort(items.begin(), items.end());
    return items;
  }

  PointClickPublisherPlugin plugin_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::PointClickPublisherPluginTest;

TEST_F(PointClickPublisherPluginTest, ListsTheTfFrames)
{
  UpdateFrames();

  EXPECT_EQ(std::vector<std::string>({"base_link", "map", "odom"}), SortedItems());
}

TEST_F(PointClickPublisherPluginTest, KeepsAChosenFrameThatTfDoesNotKnow)
{
  ChooseOutputFrame("not_in_tf");
  UpdateFrames();

  EXPECT_EQ(
    std::vector<std::string>({"base_link", "map", "not_in_tf", "odom"}), SortedItems());
  EXPECT_EQ("not_in_tf", Items().back());
  EXPECT_EQ("not_in_tf", OutputFrame()->currentText());
}

TEST_F(PointClickPublisherPluginTest, LeavesAnUpToDateListAlone)
{
  // The list is refreshed every second.  Rebuilding it each time, with
  // every frame TF has ever seen, can leave no time for anything else.
  ChooseOutputFrame("not_in_tf");
  UpdateFrames();

  int rebuilds = 0;
  QObject::connect(
    OutputFrame()->model(), &QAbstractItemModel::rowsRemoved,
    [&rebuilds]() {rebuilds++;});
  for (int i = 0; i < 3; i++) {
    UpdateFrames();
  }

  EXPECT_EQ(0, rebuilds);
  EXPECT_EQ("not_in_tf", OutputFrame()->currentText());
}

TEST_F(PointClickPublisherPluginTest, AddsNewFramesAndKeepsTheChoice)
{
  ChooseOutputFrame("odom");
  UpdateFrames();

  AddFrame("base_link", "gps");
  UpdateFrames();

  EXPECT_EQ(std::vector<std::string>({"base_link", "gps", "map", "odom"}), SortedItems());
  EXPECT_EQ("odom", OutputFrame()->currentText());
}

TEST_F(PointClickPublisherPluginTest, SelectsAFrameLoadedLater)
{
  // As when add_mapviz_display updates a display.  The frame was added to the
  // list, a second time if it was there, but not selected (#1260).
  ChooseOutputFrame("odom");
  UpdateFrames();

  ChooseOutputFrame("base_link");
  EXPECT_EQ("base_link", OutputFrame()->currentText());
  EXPECT_EQ(std::vector<std::string>({"base_link", "map", "odom"}), SortedItems());

  ChooseOutputFrame("not_in_tf");
  EXPECT_EQ("not_in_tf", OutputFrame()->currentText());

  UpdateFrames();
  EXPECT_EQ("not_in_tf", OutputFrame()->currentText());
  EXPECT_EQ(
    std::vector<std::string>({"base_link", "map", "not_in_tf", "odom"}), SortedItems());
}

TEST_F(PointClickPublisherPluginTest, IgnoresAnEmptyFrame)
{
  // Saved by a display that had no frames to choose from yet.
  ChooseOutputFrame("");
  EXPECT_EQ(0, OutputFrame()->count());

  ChooseOutputFrame("odom");
  ChooseOutputFrame("");
  EXPECT_EQ("odom", OutputFrame()->currentText());
  EXPECT_EQ(std::vector<std::string>({"odom"}), Items());
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_point_click_publisher");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
