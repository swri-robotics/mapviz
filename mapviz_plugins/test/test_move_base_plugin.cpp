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
#include <QLabel>
#include <QMouseEvent>
#include <QObject>
#include <QPointF>
#include <QPushButton>
#include <QString>
#include <Qt>
#include <QtGlobal>

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz_plugins/move_base_plugin.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "ui_move_base_config.h"  // NOLINT(build/include_subdir)

using geometry_msgs::msg::PoseWithCovarianceStamped;
using nav2_msgs::action::NavigateToPose;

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

  /// Sends a mouse event to the plugin.  Returns whether it kept the event
  /// from the map.
  bool Mouse(QEvent::Type type, const QPointF & position, Qt::MouseButton button)
  {
    const Qt::MouseButtons buttons = type == QEvent::MouseButtonRelease ?
      Qt::MouseButtons() : Qt::MouseButtons(Qt::LeftButton);
    QMouseEvent event(type, position, position, button, buttons, Qt::NoModifier);
    return plugin_.eventFilter(&canvas_, &event);
  }

  /// Checks for the action server, as is done every second.  There is none.
  void CheckServer() {plugin_.timerCallback();}

  /// Connects the plugin to an action server on the test's own node.
  void ConnectTo(const std::string & action)
  {
    plugin_.move_base_client_ = rclcpp_action::create_client<NavigateToPose>(g_node, action);
    ASSERT_TRUE(
      SpinUntil([this]() {return plugin_.move_base_client_->action_server_is_ready();}));
  }

  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  QPushButton * InitialPose() {return plugin_.ui_.pushButtonInitialPose;}
  QPushButton * GoalPose() {return plugin_.ui_.pushButtonGoalPose;}
  QPushButton * Abort() {return plugin_.ui_.pushButtonAbort;}

  rclcpp::executors::SingleThreadedExecutor executor_;
  mapviz::MapCanvas canvas_;
  MoveBasePlugin plugin_;
  rclcpp::Subscription<PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  PoseWithCovarianceStamped::ConstSharedPtr pose_;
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

TEST_F(MoveBasePluginTest, HidingTheDisplayStopsPlacingAPose)
{
  // The cursor stayed, and the next click on the map sent a pose (#1234).
  for (QPushButton * button : {InitialPose(), GoalPose()}) {
    SCOPED_TRACE(button->text().toStdString());
    plugin_.SetVisible(true);
    button->setEnabled(true);
    button->click();
    ASSERT_NE(nullptr, QApplication::overrideCursor());
    ASSERT_TRUE(Mouse(QEvent::MouseButtonPress, QPointF(30, 40), Qt::LeftButton));

    plugin_.SetVisible(false);
    ASSERT_FALSE(button->isChecked());
    EXPECT_EQ(nullptr, QApplication::overrideCursor());
    EXPECT_FALSE(Mouse(QEvent::MouseButtonRelease, QPointF(30, 90), Qt::LeftButton));
    EXPECT_FALSE(Mouse(QEvent::MouseButtonPress, QPointF(30, 40), Qt::LeftButton));

    // The buttons can still be seen in the display's settings.
    button->click();
    EXPECT_FALSE(button->isChecked());
  }

  plugin_.SetVisible(true);
  EXPECT_TRUE(InitialPose()->isEnabled());
  EXPECT_FALSE(InitialPose()->isChecked());
}

TEST_F(MoveBasePluginTest, LosingTheServerStopsPlacingAGoal)
{
  // The button was disabled but stayed checked, so it couldn't be turned off
  // and went on taking clicks (#1234).
  GoalPose()->click();
  ASSERT_TRUE(GoalPose()->isChecked());
  ASSERT_TRUE(Mouse(QEvent::MouseButtonPress, QPointF(30, 40), Qt::LeftButton));

  CheckServer();
  ASSERT_FALSE(GoalPose()->isChecked());
  EXPECT_EQ(nullptr, QApplication::overrideCursor());

  // The rest of the drag isn't used for the other kind of pose.
  InitialPose()->click();
  EXPECT_FALSE(Mouse(QEvent::MouseButtonRelease, QPointF(30, 90), Qt::LeftButton));

  // An initial pose doesn't need the server.
  CheckServer();
  EXPECT_TRUE(InitialPose()->isChecked());
}

TEST_F(MoveBasePluginTest, OnlyReleasingTheLeftButtonSendsThePose)
{
  // Releasing any button sent it (#1234).  The map didn't get the release
  // either, so it went on zooming as if the right button was still down.
  InitialPose()->click();
  EXPECT_TRUE(Mouse(QEvent::MouseButtonPress, QPointF(30, 40), Qt::LeftButton));
  for (const Qt::MouseButton button : {Qt::RightButton, Qt::MiddleButton}) {
    EXPECT_FALSE(Mouse(QEvent::MouseButtonPress, QPointF(30, 40), button));
    EXPECT_FALSE(Mouse(QEvent::MouseButtonRelease, QPointF(30, 40), button));
    EXPECT_TRUE(InitialPose()->isChecked());
  }

  Mouse(QEvent::MouseMove, QPointF(30, 90), Qt::NoButton);
  EXPECT_TRUE(Mouse(QEvent::MouseButtonRelease, QPointF(30, 90), Qt::LeftButton));
  EXPECT_FALSE(InitialPose()->isChecked());
  ASSERT_TRUE(SpinUntil([this]() {return pose_ != nullptr;}));
  EXPECT_DOUBLE_EQ(30.0, pose_->pose.pose.position.x);
  EXPECT_NEAR(std::sqrt(0.5), pose_->pose.pose.orientation.z, 1e-6);
}

TEST_F(MoveBasePluginTest, IgnoresTheResultOfAReplacedGoal)
{
  // The display said that the goal was aborted while the robot was on its way
  // to the new one (#1363).
  using ServerGoal = rclcpp_action::ServerGoalHandle<NavigateToPose>;
  std::vector<std::shared_ptr<ServerGoal>> goals;
  const auto server = rclcpp_action::create_server<NavigateToPose>(
    g_node, "~/navigate_to_pose",
    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavigateToPose::Goal>) {
      return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [](std::shared_ptr<ServerGoal>) {return rclcpp_action::CancelResponse::ACCEPT;},
    [&goals](std::shared_ptr<ServerGoal> goal) {goals.push_back(goal);});
  ConnectTo("~/navigate_to_pose");

  // The goal that each update from the server is for.
  std::vector<quint64> updates;
  QObject::connect(
    &plugin_, &mapviz_plugins::MoveBasePlugin::ActionStatusChanged, &plugin_,
    [&updates](int, quint64 goal) {updates.push_back(goal);});
  const auto send_goal = [&]() {
      CheckServer();
      GoalPose()->click();
      ASSERT_TRUE(GoalPose()->isChecked());
      Drag(QPointF(30, 40), QPointF(30, 90));
    };

  send_goal();
  ASSERT_TRUE(SpinUntil([&]() {return updates == std::vector<quint64>{1};}));
  send_goal();
  ASSERT_TRUE(SpinUntil([&]() {return updates == std::vector<quint64>{1, 2};}));
  ASSERT_EQ(2u, goals.size());

  goals[0]->abort(std::make_shared<NavigateToPose::Result>());
  ASSERT_TRUE(SpinUntil([&]() {return updates == std::vector<quint64>{1, 2, 1};}));
  CheckServer();
  EXPECT_EQ("Goal active", Status());

  // The result of the latest goal is still shown.
  goals[1]->abort(std::make_shared<NavigateToPose::Result>());
  ASSERT_TRUE(SpinUntil([&]() {return updates == std::vector<quint64>{1, 2, 1, 2};}));
  CheckServer();
  EXPECT_EQ("Goal aborted by server", Status());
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
