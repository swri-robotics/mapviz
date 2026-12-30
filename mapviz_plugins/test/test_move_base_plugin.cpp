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
#include <QApplication>
#include <QEvent>
#include <QMouseEvent>
#include <QPointF>
#include <QPushButton>
#include <Qt>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz_plugins/move_base_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "ui_move_base_config.h"  // NOLINT(build/include_subdir)

using geometry_msgs::msg::PoseWithCovarianceStamped;

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

namespace mapviz_plugins
{
class MoveBasePluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    executor_.add_node(g_node);
    plugin_.SetNode(*g_node);
    plugin_.SetTargetFrame("map");
    // Initialize() also needs an OpenGL context, so set up what it would.
    plugin_.map_canvas_ = &canvas_;
    plugin_.init_pose_pub_ =
      g_node->create_publisher<PoseWithCovarianceStamped>("~/initialpose", rclcpp::QoS(1));
    pose_sub_ = g_node->create_subscription<PoseWithCovarianceStamped>(
      "~/initialpose", rclcpp::QoS(1),
      [this](PoseWithCovarianceStamped::ConstSharedPtr pose) {pose_ = pose;});
    ASSERT_TRUE(SpinUntil([this]() {return plugin_.init_pose_pub_->get_subscription_count() > 0;}));
  }

  /// Handles messages until @p condition is true, for up to about ten seconds.
  template<typename Condition>
  bool SpinUntil(Condition condition)
  {
    for (int i = 0; i < 1000 && !condition(); i++) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return condition();
  }

  /// Drags the mouse over the canvas, whose view hasn't been moved, so its
  /// coordinates are those of the fixed frame.
  void Drag(const QPointF & from, const QPointF & to)
  {
    Mouse(QEvent::MouseButtonPress, from, Qt::LeftButton);
    Mouse(QEvent::MouseMove, to, Qt::NoButton);
    Mouse(QEvent::MouseButtonRelease, to, Qt::LeftButton);
  }

  /// Checks for the action server, as is done every second.
  void CheckServer() {plugin_.timerCallback();}

  QPushButton * InitialPose() {return plugin_.ui_.pushButtonInitialPose;}
  QPushButton * GoalPose() {return plugin_.ui_.pushButtonGoalPose;}
  QPushButton * Abort() {return plugin_.ui_.pushButtonAbort;}

  rclcpp::executors::SingleThreadedExecutor executor_;
  mapviz::MapCanvas canvas_;
  MoveBasePlugin plugin_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  PoseWithCovarianceStamped::ConstSharedPtr pose_;

private:
  void Mouse(QEvent::Type type, const QPointF & position, Qt::MouseButton button)
  {
    const Qt::MouseButtons buttons = type == QEvent::MouseButtonRelease ?
      Qt::MouseButtons() : Qt::MouseButtons(Qt::LeftButton);
    QMouseEvent event(type, position, position, button, buttons, Qt::NoModifier);
    plugin_.eventFilter(&canvas_, &event);
  }
};
}  // namespace mapviz_plugins

using mapviz_plugins::MoveBasePluginTest;

TEST_F(MoveBasePluginTest, PlacesAnInitialPoseWithoutTheActionServer)
{
  // The button was disabled, so a localization node running on its own
  // couldn't be given a pose (#1233).
  CheckServer();
  EXPECT_FALSE(GoalPose()->isEnabled());
  EXPECT_FALSE(Abort()->isEnabled());
  ASSERT_TRUE(InitialPose()->isEnabled());

  InitialPose()->click();
  ASSERT_TRUE(InitialPose()->isChecked());
  Drag(QPointF(30, 40), QPointF(30, 90));
  EXPECT_FALSE(InitialPose()->isChecked());

  ASSERT_TRUE(SpinUntil([this]() {return pose_ != nullptr;}));
  EXPECT_EQ("map", pose_->header.frame_id);
  EXPECT_DOUBLE_EQ(30.0, pose_->pose.pose.position.x);
  EXPECT_DOUBLE_EQ(40.0, pose_->pose.pose.position.y);
  // Facing +y.
  EXPECT_NEAR(std::sqrt(0.5), pose_->pose.pose.orientation.z, 1e-6);
  EXPECT_NEAR(std::sqrt(0.5), pose_->pose.pose.orientation.w, 1e-6);
}

TEST_F(MoveBasePluginTest, SendsTheInitialPoseWithACovariance)
{
  // It was all zeros, which means the pose is exact (#1233).
  InitialPose()->click();
  Drag(QPointF(30, 40), QPointF(30, 90));
  ASSERT_TRUE(SpinUntil([this]() {return pose_ != nullptr;}));

  std::array<double, 36> expected{};
  expected[0] = 0.25;
  expected[7] = 0.25;
  expected[35] = std::pow(15.0 * M_PI / 180.0, 2);
  for (size_t i = 0; i < expected.size(); i++) {
    EXPECT_NEAR(expected[i], pose_->pose.covariance[i], 1e-9) << "at " << i;
  }
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_move_base_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
