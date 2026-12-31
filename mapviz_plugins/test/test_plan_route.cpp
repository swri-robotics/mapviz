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
#include <QCheckBox>
#include <QCoreApplication>
#include <QEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QObject>
#include <QPointF>
#include <QString>
#include <Qt>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <marti_nav_msgs/msg/route.hpp>
#include <marti_nav_msgs/srv/plan_route.hpp>
#include <rclcpp/rclcpp.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz_plugins/plan_route_plugin.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
#include "ui_plan_route_config.h"  // NOLINT(build/include_subdir)
#include <marti_nav_msgs/msg/route_point.hpp>
// IWYU pragma: no_include <compare>

using marti_nav_msgs::srv::PlanRoute;

namespace
{
rclcpp::Node::SharedPtr g_node;

/// Stands in for a route planner: records each request and answers with a
/// route of a point per waypoint, at least two, from "start" to "end", or
/// with a failure.
class MockPlanner
{
public:
  MockPlanner(const std::string & service, bool succeed)
  : succeed_(succeed)
  {
    service_ = g_node->create_service<PlanRoute>(
      service,
      [this](
        const std::shared_ptr<PlanRoute::Request> request,
        std::shared_ptr<PlanRoute::Response> response)
      {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          requests_.push_back(*request);
        }
        response->success = succeed_;
        if (!succeed_) {
          response->message = "No route between the waypoints.";
          return;
        }
        response->route.header.frame_id = "wgs84";
        const size_t count = std::max<size_t>(2, request->waypoints.size());
        for (size_t i = 0; i < count; i++) {
          marti_nav_msgs::msg::RoutePoint point;
          point.id = i == 0 ? "start" : i + 1 == count ? "end" : "via";
          point.pose.orientation.w = 1.0;
          response->route.route_points.push_back(point);
        }
      });
  }

  std::vector<PlanRoute::Request> Requests()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return requests_;
  }

private:
  const bool succeed_;
  rclcpp::Service<PlanRoute>::SharedPtr service_;
  std::mutex mutex_;
  std::vector<PlanRoute::Request> requests_;
};

std::vector<geometry_msgs::msg::Pose> Waypoints(size_t count)
{
  std::vector<geometry_msgs::msg::Pose> waypoints(count);
  for (size_t i = 0; i < count; i++) {
    waypoints[i].position.x = -98.6 + 0.001 * static_cast<double>(i);
    waypoints[i].position.y = 29.45;
    waypoints[i].orientation.w = 1.0;
  }
  return waypoints;
}

/// Service responses reach the plugin through the ROS spin thread and a
/// queued Qt signal, so keep the Qt event loop turning while waiting.
bool WaitFor(const std::function<bool()> & condition)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!condition()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}

/// Two waypoints far enough apart to press on either.
std::vector<geometry_msgs::msg::Pose> WaypointsOnCanvas()
{
  std::vector<geometry_msgs::msg::Pose> waypoints(2);
  waypoints[0].position.x = 20;
  waypoints[0].position.y = 20;
  waypoints[1].position.x = 80;
  waypoints[1].position.y = 20;
  return waypoints;
}

void AddTransform(tf2_ros::Buffer & buffer, const std::string & parent, const std::string & child)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = parent;
  transform.child_frame_id = child;
  transform.transform.rotation.w = 1.0;
  buffer.setTransform(transform, "test_plan_route", true);
}
}  // namespace

namespace mapviz_plugins
{
class PlanRoutePluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Mapviz spins its node on a background thread; do the same so the mock
    // planner and the plugin's service client both get serviced.  Spin in
    // short slices until told to stop rather than calling spin(): on Jazzy,
    // a cancel() that lands before spin() has started is lost, and spin()
    // then never returns.
    executor_.add_node(g_node);
    spinning_ = true;
    spin_thread_ = std::thread(
      [this]() {
        while (spinning_) {
          executor_.spin_once(std::chrono::milliseconds(10));
        }
      });
    plugin_.SetNode(*g_node);
    // Connected after the plugin's own handler, so it counts each response
    // once the plugin has dealt with it.
    QObject::connect(
      &plugin_, &PlanRoutePlugin::PlanRouteCompleted, &plugin_,
      [this]() {responses_++;});
  }

  void TearDown() override
  {
    spinning_ = false;
    spin_thread_.join();
    executor_.remove_node(g_node);
  }

  void SetService(const std::string & service) {plugin_.ui_.service->setText(service.c_str());}
  void SetTopic(const std::string & topic) {plugin_.ui_.topic->setText(topic.c_str());}
  void SetStartFromVehicle(bool start) {plugin_.ui_.start_from_vehicle->setChecked(start);}

  /// Places waypoints as if they had been clicked, then plans.
  void Plan(const std::vector<geometry_msgs::msg::Pose> & waypoints)
  {
    plugin_.waypoints_ = waypoints;
    plugin_.PlanRoute();
  }

  void Publish() {plugin_.PublishRoute();}

  /// What the plugin's one second timer does.
  void Retry() {plugin_.Retry();}

  /// SetVisible() would also hook the map canvas, which needs Initialize().
  void SetVisible(bool visible) {plugin_.visible_ = visible;}

  bool HasPreview() const {return static_cast<bool>(plugin_.route_preview_);}

  void Clear() {plugin_.Clear();}

  /// Hands over a TF buffer and fixes the map frame, as Initialize() and
  /// SetTargetFrame() would; both need more than this test has.
  void UseTf(const std::shared_ptr<tf2_ros::Buffer> & buffer)
  {
    plugin_.tf_buf_ = buffer;
    plugin_.tf_manager_ =
      std::make_shared<swri_transform_util::TransformManager>(g_node, buffer);
    plugin_.target_frame_ = "map";
  }

  void Draw() {plugin_.Draw(0.0, 0.0, 1.0);}

  /// Sends the canvas's mouse events to the plugin, as Initialize() does.  The
  /// map frame is wgs84 and the canvas is never shown, so a waypoint's
  /// longitude and latitude are also its pixel.
  void UseCanvas()
  {
    UseTf(std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
    plugin_.target_frame_ = "wgs84";
    plugin_.map_canvas_ = &canvas_;
    canvas_.installEventFilter(&plugin_);
  }

  /// Sends a mouse event to the plugin and returns whether it used the event.
  bool Mouse(QEvent::Type type, const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    const bool moved = type == QEvent::MouseMove;
    QMouseEvent event(
      type, position, position, moved ? Qt::NoButton : button,
      type == QEvent::MouseButtonRelease ? Qt::NoButton : button, Qt::NoModifier);
    return plugin_.eventFilter(&canvas_, &event);
  }

  /// Presses the left button at @p from and moves to @p to in ten steps.
  void Drag(const QPointF & from, const QPointF & to)
  {
    EXPECT_TRUE(Mouse(QEvent::MouseButtonPress, from));
    for (int i = 1; i <= 10; i++) {
      EXPECT_TRUE(Mouse(QEvent::MouseMove, from + (to - from) * (i / 10.0)));
    }
  }

  /// Hides or shows the display the way its check box does.
  void ToggleVisible(bool visible) {plugin_.SetVisible(visible);}

  /// Has every transform fail, as when the map frame goes away.
  void LoseTransforms() {plugin_.target_frame_ = "gone";}

  QPointF WaypointAt(size_t i) const
  {
    return {plugin_.waypoints_[i].position.x, plugin_.waypoints_[i].position.y};
  }

  /// Waits until the plugin has handled @p count service responses.
  ::testing::AssertionResult WaitForResponses(int count)
  {
    if (!WaitFor([this, count]() {return responses_ >= count;})) {
      return ::testing::AssertionFailure() << responses_ << " response(s)";
    }
    return ::testing::AssertionSuccess();
  }

  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  /// Plans with @p waypoints and waits for the planner's route.
  ::testing::AssertionResult PlanAndWait(const std::vector<geometry_msgs::msg::Pose> & waypoints)
  {
    Plan(waypoints);
    if (!WaitFor([this]() {return HasPreview();})) {
      return ::testing::AssertionFailure() << "no route; status: " << Status();
    }
    return ::testing::AssertionSuccess();
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  std::atomic<bool> spinning_{false};
  std::thread spin_thread_;
  // Outlives the plugin, which removes its event filter from it.
  mapviz::MapCanvas canvas_;
  PlanRoutePlugin plugin_;
  int responses_ = 0;
};
}  // namespace mapviz_plugins

using mapviz_plugins::PlanRoutePluginTest;

TEST_F(PlanRoutePluginTest, PlansThroughTheService)
{
  MockPlanner planner("/test_plan_route/plans", true);
  SetService("/test_plan_route/plans");

  ASSERT_TRUE(PlanAndWait(Waypoints(3)));

  const std::vector<PlanRoute::Request> requests = planner.Requests();
  ASSERT_EQ(1u, requests.size());
  EXPECT_EQ(3u, requests[0].waypoints.size());
  EXPECT_FALSE(requests[0].plan_from_vehicle);
  EXPECT_EQ("OK", Status());
}

TEST_F(PlanRoutePluginTest, PlansFromTheVehicleWithOneWaypoint)
{
  MockPlanner planner("/test_plan_route/from_vehicle", true);
  SetService("/test_plan_route/from_vehicle");
  SetStartFromVehicle(true);

  // The vehicle's position is the other end of the route.
  ASSERT_TRUE(PlanAndWait(Waypoints(1)));

  const std::vector<PlanRoute::Request> requests = planner.Requests();
  ASSERT_EQ(1u, requests.size());
  EXPECT_EQ(1u, requests[0].waypoints.size());
  EXPECT_TRUE(requests[0].plan_from_vehicle);
}

TEST_F(PlanRoutePluginTest, DoesNotPlanWithOneWaypoint)
{
  MockPlanner planner("/test_plan_route/one_waypoint", true);
  SetService("/test_plan_route/one_waypoint");

  Plan(Waypoints(1));

  EXPECT_FALSE(WaitFor([&planner]() {return !planner.Requests().empty();}));
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, PublishesThePlannedRoute)
{
  MockPlanner planner("/test_plan_route/publishes", true);
  SetService("/test_plan_route/publishes");
  ASSERT_TRUE(PlanAndWait(Waypoints(2)));

  std::mutex mutex;
  std::vector<marti_nav_msgs::msg::Route> received;
  auto subscription = g_node->create_subscription<marti_nav_msgs::msg::Route>(
    "/test_plan_route/route", 10,
    [&](marti_nav_msgs::msg::Route::ConstSharedPtr route) {
      std::lock_guard<std::mutex> lock(mutex);
      received.push_back(*route);
    });

  SetTopic("/test_plan_route/route");
  Publish();

  ASSERT_TRUE(
    WaitFor(
      [&]() {
        std::lock_guard<std::mutex> lock(mutex);
        return !received.empty();
      }));
  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_EQ(2u, received[0].route_points.size());
  EXPECT_EQ("start", received[0].route_points[0].id);
  EXPECT_EQ("end", received[0].route_points[1].id);
}

TEST_F(PlanRoutePluginTest, RefusesToPublishWithoutATopic)
{
  MockPlanner planner("/test_plan_route/no_topic", true);
  SetService("/test_plan_route/no_topic");
  ASSERT_TRUE(PlanAndWait(Waypoints(2)));

  // An empty topic used to skip creating the publisher and then publish
  // through a null pointer (#918).
  SetTopic("");
  EXPECT_NO_THROW(Publish());
  EXPECT_EQ("Route topic may not be empty", Status());

  SetTopic("   ");
  EXPECT_NO_THROW(Publish());
  EXPECT_EQ("Route topic may not be empty", Status());
}

TEST_F(PlanRoutePluginTest, ReportsAnUnavailableService)
{
  SetService("/test_plan_route/nobody_home");

  Plan(Waypoints(2));

  EXPECT_EQ("Service is unavailable", Status());
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, ReportsAFailedPlan)
{
  MockPlanner planner("/test_plan_route/fails", false);
  SetService("/test_plan_route/fails");

  Plan(Waypoints(2));

  ASSERT_TRUE(WaitFor([this]() {return Status() == "No route between the waypoints";}))
    << "status: " << Status();
  EXPECT_FALSE(HasPreview());

  // Nothing to publish, so publishing does nothing.
  SetTopic("/test_plan_route/failed_route");
  EXPECT_NO_THROW(Publish());
  EXPECT_EQ(0u, g_node->count_publishers("/test_plan_route/failed_route"));
}

TEST_F(PlanRoutePluginTest, DoesNotReplanAfterARoute)
{
  MockPlanner planner("/test_plan_route/no_replan", true);
  SetService("/test_plan_route/no_replan");
  ASSERT_TRUE(PlanAndWait(Waypoints(2)));

  // Planning again would drop the preview until the new route arrived.
  Retry();
  EXPECT_TRUE(HasPreview());
  EXPECT_EQ(1u, planner.Requests().size());
}

TEST_F(PlanRoutePluginTest, RetriesAnUnavailableService)
{
  SetService("/test_plan_route/late_planner");
  Plan(Waypoints(2));
  ASSERT_EQ("Service is unavailable", Status());

  // The service is discovered asynchronously, so keep retrying as the timer
  // does.  Once a request is out, retrying sends no more.
  MockPlanner planner("/test_plan_route/late_planner", true);
  ASSERT_TRUE(WaitFor([this]() {Retry(); return HasPreview();})) << "status: " << Status();
  EXPECT_EQ(1u, planner.Requests().size());
}

TEST_F(PlanRoutePluginTest, RetriesAFailedPlan)
{
  MockPlanner planner("/test_plan_route/retry_fails", false);
  SetService("/test_plan_route/retry_fails");
  Plan(Waypoints(2));
  ASSERT_TRUE(WaitFor([this]() {return Status() == "No route between the waypoints";}))
    << "status: " << Status();

  Retry();
  EXPECT_TRUE(WaitFor([&planner]() {return planner.Requests().size() == 2u;}))
    << planner.Requests().size() << " request(s)";
}

TEST_F(PlanRoutePluginTest, PlansOnceShownAgain)
{
  MockPlanner planner("/test_plan_route/hidden", true);
  SetService("/test_plan_route/hidden");

  SetVisible(false);
  Plan(Waypoints(2));
  Retry();
  EXPECT_FALSE(HasPreview());

  SetVisible(true);
  Retry();
  EXPECT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();
}

TEST_F(PlanRoutePluginTest, IgnoresARouteRequestedBeforeClearing)
{
  MockPlanner planner("/test_plan_route/cleared", true);
  SetService("/test_plan_route/cleared");

  // The route can only arrive once the Qt event loop runs, after Clear().
  Plan(Waypoints(2));
  Clear();

  ASSERT_TRUE(WaitForResponses(1));
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, IgnoresARouteForWaypointsSinceRemoved)
{
  MockPlanner planner("/test_plan_route/removed", true);
  SetService("/test_plan_route/removed");

  // As when a waypoint is removed before the route arrives, leaving too few
  // to plan with.
  Plan(Waypoints(2));
  Plan(Waypoints(1));

  ASSERT_TRUE(WaitForResponses(1));
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, PlansWhenStartFromVehicleIsToggled)
{
  MockPlanner planner("/test_plan_route/toggled", true);
  SetService("/test_plan_route/toggled");
  Plan(Waypoints(1));
  ASSERT_FALSE(HasPreview());

  // Starting from the vehicle makes one waypoint enough.
  SetStartFromVehicle(true);
  ASSERT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();
  EXPECT_TRUE(planner.Requests().back().plan_from_vehicle);

  // Without it, one waypoint is too few, so the route goes away.
  SetStartFromVehicle(false);
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, ReportsARejectedServiceName)
{
  SetService("/test_plan_route/not a service");

  EXPECT_NO_THROW(Plan(Waypoints(2)));

  EXPECT_EQ(0u, Status().rfind("Invalid service name", 0)) << "status: " << Status();
  EXPECT_FALSE(HasPreview());
}

TEST_F(PlanRoutePluginTest, ReportsARejectedRouteTopic)
{
  MockPlanner planner("/test_plan_route/rejected_topic", true);
  SetService("/test_plan_route/rejected_topic");
  ASSERT_TRUE(PlanAndWait(Waypoints(2)));

  SetTopic("/test_plan_route/not a topic");
  EXPECT_NO_THROW(Publish());

  EXPECT_EQ(0u, Status().rfind("Invalid topic name", 0)) << "status: " << Status();
}

TEST_F(PlanRoutePluginTest, DoesNotWaitForAWgs84FrameTfCannotConnect)
{
  // Plan Route looks wgs84 up in every frame it draws and on every click.
  // When TF had a frame named wgs84 that it couldn't connect to the fixed
  // frame, each lookup waited 100 ms on the GUI thread.  Like Mapviz's, the
  // buffer says a thread of its own fills it, so lookups wait for it.
  auto buffer = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
  buffer->setUsingDedicatedThread(true);
  AddTransform(*buffer, "map", "world");
  AddTransform(*buffer, "gps_root", "wgs84");
  UseTf(buffer);

  // Without the fix, these took 2 s.
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < 20; ++i) {
    Draw();
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
}

TEST_F(PlanRoutePluginTest, PlansOnceForADraggedWaypoint)
{
  MockPlanner planner("/test_plan_route/dragged", true);
  SetService("/test_plan_route/dragged");
  UseCanvas();
  ASSERT_TRUE(PlanAndWait(WaypointsOnCanvas()));

  // Each move used to drop the preview and send another request (#1259).
  Drag(QPointF(80, 20), QPointF(80, 70));
  EXPECT_EQ(QPointF(80, 70), WaypointAt(1));
  EXPECT_TRUE(HasPreview());

  EXPECT_TRUE(Mouse(QEvent::MouseButtonRelease, QPointF(80, 75)));
  EXPECT_FALSE(HasPreview());
  ASSERT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();

  // The service answers in order, so any requests from the moves are here too.
  const std::vector<PlanRoute::Request> requests = planner.Requests();
  ASSERT_EQ(2u, requests.size());
  EXPECT_DOUBLE_EQ(80, requests[1].waypoints[1].position.x);
  EXPECT_DOUBLE_EQ(75, requests[1].waypoints[1].position.y);

  // Without the button held, moving the mouse moves nothing.
  EXPECT_FALSE(Mouse(QEvent::MouseMove, QPointF(80, 90), Qt::NoButton));
  EXPECT_EQ(QPointF(80, 75), WaypointAt(1));
}

TEST_F(PlanRoutePluginTest, PlansAfterADragThatHidingTheDisplayEnds)
{
  MockPlanner planner("/test_plan_route/drag_hidden", true);
  SetService("/test_plan_route/drag_hidden");
  UseCanvas();
  ASSERT_TRUE(PlanAndWait(WaypointsOnCanvas()));

  // The display doesn't see the mouse released, so the route to where the
  // waypoint was must not stay.
  Drag(QPointF(80, 20), QPointF(80, 70));
  ToggleVisible(false);
  EXPECT_FALSE(HasPreview());

  ToggleVisible(true);
  EXPECT_FALSE(Mouse(QEvent::MouseMove, QPointF(80, 90), Qt::NoButton));
  EXPECT_EQ(QPointF(80, 70), WaypointAt(1));
  Retry();
  ASSERT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();
  EXPECT_DOUBLE_EQ(70, planner.Requests().back().waypoints[1].position.y);
}

TEST_F(PlanRoutePluginTest, PlansAfterADragThatAnotherButtonEnds)
{
  MockPlanner planner("/test_plan_route/drag_interrupted", true);
  SetService("/test_plan_route/drag_interrupted");
  UseCanvas();
  ASSERT_TRUE(PlanAndWait(WaypointsOnCanvas()));

  Drag(QPointF(80, 20), QPointF(80, 70));
  Mouse(QEvent::MouseButtonPress, QPointF(80, 70), Qt::MiddleButton);
  EXPECT_FALSE(HasPreview());
  ASSERT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();
  EXPECT_DOUBLE_EQ(70, planner.Requests().back().waypoints[1].position.y);
}

TEST_F(PlanRoutePluginTest, PlansAfterADragThatLosesItsTransform)
{
  MockPlanner planner("/test_plan_route/drag_no_transform", true);
  SetService("/test_plan_route/drag_no_transform");
  UseCanvas();
  ASSERT_TRUE(PlanAndWait(WaypointsOnCanvas()));

  // The waypoint stays where it was last dragged to.
  Drag(QPointF(80, 20), QPointF(80, 70));
  LoseTransforms();
  EXPECT_TRUE(Mouse(QEvent::MouseButtonRelease, QPointF(80, 75)));
  EXPECT_FALSE(HasPreview());
  ASSERT_TRUE(WaitFor([this]() {return HasPreview();})) << "status: " << Status();
  EXPECT_DOUBLE_EQ(70, planner.Requests().back().waypoints[1].position.y);
}

TEST_F(PlanRoutePluginTest, ClearingEndsADrag)
{
  MockPlanner planner("/test_plan_route/drag_cleared", true);
  SetService("/test_plan_route/drag_cleared");
  UseCanvas();
  ASSERT_TRUE(PlanAndWait(WaypointsOnCanvas()));

  Drag(QPointF(80, 20), QPointF(80, 70));
  Clear();
  EXPECT_FALSE(Mouse(QEvent::MouseMove, QPointF(80, 75)));
  EXPECT_FALSE(Mouse(QEvent::MouseButtonRelease, QPointF(80, 75)));
  EXPECT_FALSE(HasPreview());
  EXPECT_EQ(1u, planner.Requests().size());
}

int main(int argc, char ** argv)
{
  // The plugin builds a QWidget based config panel in its constructor, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_plan_route");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
