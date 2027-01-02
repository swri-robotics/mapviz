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
#include <QCoreApplication>
#include <QImage>
#include <QPainter>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/read_setting.hpp>
#include <mapviz/topic_source.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
// IWYU pragma: no_include <compare>

namespace
{
rclcpp::Node::SharedPtr g_node;

/// The smallest concrete plugin, exposing the protected helpers that every
/// real plugin builds on.
class TestPlugin : public mapviz::MapvizPlugin
{
public:
  using MapvizPlugin::Initialize;
  using MapvizPlugin::LoadQosConfig;
  using MapvizPlugin::SaveQosConfig;
  using MapvizPlugin::Subscribe;
  using MapvizPlugin::TopicSource;
  using MapvizPlugin::TrimString;

  bool Initialize(QOpenGLWidget *) override {return true;}
  void Shutdown() override {}
  void PrintError(const std::string &) override {}
  void PrintInfo(const std::string &) override {}
  void PrintWarning(const std::string &) override {}

protected:
  void Draw(double, double, double) override {}
  void Transform() override {}
  void LoadConfig(const YAML::Node &, const std::string &) override {}
  void SaveConfig(YAML::Emitter &, const std::string &) override {}
};

/// Counts how often it is transformed, and paints as well as draws.
class CountingPlugin : public TestPlugin
{
public:
  CountingPlugin() {initialized_ = true;}

  bool SupportsPainting() override {return true;}

  int transforms = 0;

protected:
  void Transform() override {transforms++;}
};

/// Throws from everything mapviz calls for a message or a frame, and keeps the
/// errors it shows.
class ThrowingPlugin : public TestPlugin
{
public:
  ThrowingPlugin() {initialized_ = true;}

  void PrintError(const std::string & message) override {errors.push_back(message);}
  bool SupportsPainting() override {return true;}

  bool transform_throws = false;
  std::vector<std::string> errors;

protected:
  void Transform() override
  {
    if (transform_throws) {
      throw std::runtime_error("no transform");
    }
  }
  void Draw(double, double, double) override {throw std::runtime_error("no drawing");}
  void Paint(QPainter *, double, double, double) override
  {
    throw std::runtime_error("no painting");
  }
};

/// Draws and paints @p plugin as the map canvas does each frame.
void Frame(mapviz::MapvizPlugin & plugin)
{
  plugin.DrawPlugin(0.0, 0.0, 1.0);
  QImage image(4, 4, QImage::Format_ARGB32);
  QPainter painter(&image);
  plugin.PaintPlugin(&painter, 0.0, 0.0, 1.0);
}

/// A profile where every persisted field differs from rmw_qos_profile_default,
/// so a field that is dropped anywhere shows up as a mismatch.
rmw_qos_profile_t NonDefaultQos()
{
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.depth = 7;
  qos.history = RMW_QOS_POLICY_HISTORY_KEEP_ALL;
  qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  return qos;
}

YAML::Node SaveQos(
  const TestPlugin & plugin, const rmw_qos_profile_t & qos,
  const std::string & prefix)
{
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveQosConfig(emitter, qos, prefix);
  emitter << YAML::EndMap;
  return YAML::Load(emitter.c_str());
}

void ExpectSameQos(const rmw_qos_profile_t & expected, const rmw_qos_profile_t & actual)
{
  EXPECT_EQ(expected.depth, actual.depth);
  EXPECT_EQ(expected.history, actual.history);
  EXPECT_EQ(expected.reliability, actual.reliability);
  EXPECT_EQ(expected.durability, actual.durability);
}
}  // namespace

TEST(QosConfig, RoundTripsEveryField)
{
  TestPlugin plugin;
  const rmw_qos_profile_t saved = NonDefaultQos();

  rmw_qos_profile_t loaded = rmw_qos_profile_default;
  plugin.LoadQosConfig(SaveQos(plugin, saved, ""), loaded);

  ExpectSameQos(saved, loaded);
}

TEST(QosConfig, RoundTripsEveryFieldWithPrefix)
{
  TestPlugin plugin;
  const rmw_qos_profile_t saved = NonDefaultQos();

  // Plugins with two subscriptions, like the route plugin, keep them apart
  // with a prefix.
  rmw_qos_profile_t loaded = rmw_qos_profile_default;
  plugin.LoadQosConfig(SaveQos(plugin, saved, "position"), loaded, "position");

  ExpectSameQos(saved, loaded);
}

TEST(QosConfig, PrefixesDoNotCollide)
{
  TestPlugin plugin;
  const rmw_qos_profile_t saved = NonDefaultQos();

  rmw_qos_profile_t loaded = rmw_qos_profile_default;
  plugin.LoadQosConfig(SaveQos(plugin, saved, "route"), loaded, "position");

  ExpectSameQos(rmw_qos_profile_default, loaded);
}

TEST(QosConfig, ReadsTheKeysWrittenToConfigFiles)
{
  TestPlugin plugin;

  // Saved configs already use these key names, so load and save both have to
  // keep using them.  A misspelled key in either direction (see #822) makes
  // the setting silently fall back to its default.
  rmw_qos_profile_t loaded = rmw_qos_profile_default;
  plugin.LoadQosConfig(
    YAML::Load(
      "qos_depth: 7\n"
      "qos_history: 2\n"
      "qos_reliability: 2\n"
      "qos_durability: 1\n"),
    loaded);
  ExpectSameQos(NonDefaultQos(), loaded);

  YAML::Node saved = SaveQos(plugin, NonDefaultQos(), "");
  EXPECT_EQ(7, saved["qos_depth"].as<int>());
  EXPECT_EQ(2, saved["qos_history"].as<int>());
  EXPECT_EQ(2, saved["qos_reliability"].as<int>());
  EXPECT_EQ(1, saved["qos_durability"].as<int>());
}

TEST(QosConfig, KeepsCurrentValuesForMissingKeys)
{
  TestPlugin plugin;

  // Configs written before the QoS settings existed have none of these keys.
  rmw_qos_profile_t loaded = NonDefaultQos();
  plugin.LoadQosConfig(YAML::Load("topic: /fix\n"), loaded);

  ExpectSameQos(NonDefaultQos(), loaded);
}

TEST(QosConfig, IgnoresValuesThatAreNotSettings)
{
  // These were cast to the rmw enums as they were, and rcl then refused the
  // subscription.
  TestPlugin plugin;
  const rmw_qos_profile_t before = NonDefaultQos();
  for (const char * bad : {"-1", "3", "4", "99", "2147483647"}) {
    SCOPED_TRACE(bad);
    YAML::Node node;
    node["qos_history"] = bad;
    node["qos_reliability"] = bad;
    node["qos_durability"] = bad;
    node["qos_depth"] = "-5";
    rmw_qos_profile_t qos = before;
    plugin.LoadQosConfig(node, qos);
    ExpectSameQos(before, qos);
  }
}

/// A TestPlugin with a few settings of its own.
class ConfiguredPlugin : public TestPlugin
{
public:
  int size = 1;
  std::string color = "red";
  rmw_qos_profile_t qos = rmw_qos_profile_default;

protected:
  void LoadConfig(const YAML::Node & node, const std::string &) override
  {
    size = ReadSetting<int>(node, "size").value_or(size);
    LoadQosConfig(node, qos);
    color = ReadSetting<std::string>(node, "color").value_or(color);
  }
};

TEST(LoadConfigPlugin, LoadsTheSettingsAfterOneThatCannotBeRead)
{
  // The first bad value used to keep the rest from loading, and their defaults
  // were saved when mapviz exited (see #1182).
  ConfiguredPlugin plugin;
  try {
    plugin.LoadConfigPlugin(
      YAML::Load("size: large\nqos_depth: deep\nqos_history: 2\ncolor: blue\n"), "");
    ADD_FAILURE() << "The unreadable settings weren't reported";
  } catch (const mapviz::UnreadableSettings & e) {
    const std::string message = e.what();
    EXPECT_NE(std::string::npos, message.find("size (")) << message;
    EXPECT_NE(std::string::npos, message.find("; qos_depth (")) << message;
    EXPECT_EQ(std::string::npos, message.find("color")) << message;
  }

  EXPECT_EQ(1, plugin.size);
  EXPECT_EQ("blue", plugin.color);
  EXPECT_EQ(rmw_qos_profile_default.depth, plugin.qos.depth);
  EXPECT_EQ(RMW_QOS_POLICY_HISTORY_KEEP_ALL, plugin.qos.history);

  // What one config got wrong isn't reported for the next one.
  EXPECT_NO_THROW(plugin.LoadConfigPlugin(YAML::Load("size: 3\n"), ""));
  EXPECT_EQ(3, plugin.size);
}

/// A TestPlugin that keeps what it reports through PrintError().
class ErrorRecordingPlugin : public TestPlugin
{
public:
  void PrintError(const std::string & message) override {errors.push_back(message);}
  std::vector<std::string> errors;
};

TEST(Subscribe, ReportsASubscriptionTheMiddlewareRefuses)
{
  ErrorRecordingPlugin plugin;
  plugin.SetNode(*g_node);
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.reliability = RMW_QOS_POLICY_RELIABILITY_UNKNOWN;

  // rcl's error used to escape, leaving the display without a subscription
  // and without saying why.
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub;
  EXPECT_NO_THROW(
    plugin.Subscribe<std_msgs::msg::String>(
      "/test_mapviz_plugin/refused", qos, sub, [](std_msgs::msg::String::ConstSharedPtr) {}));
  EXPECT_FALSE(sub);
  ASSERT_EQ(1u, plugin.errors.size());
  EXPECT_EQ(0u, plugin.errors[0].rfind("Could not subscribe to /test_mapviz_plugin/refused", 0))
    << plugin.errors[0];
}

/// A TestPlugin ready to look up transforms, as Initialize() leaves it.
class TransformingPlugin : public TestPlugin
{
public:
  TransformingPlugin()
  {
    SetNode(*g_node);
    tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
    initialized_ = true;
    SetTargetFrame("map");
  }
};

TEST(GetTransform, HandlesTheLatestStampAMessageCanHave)
{
  // tf2::timeFromSec() throws for 2^31 seconds or more, which ended the
  // laser scan display's lookup partway, with latest transforms left off.
  TransformingPlugin plugin;
  swri_transform_util::Transform transform;
  const rclcpp::Time latest(std::numeric_limits<int32_t>::max(), 999999999, RCL_ROS_TIME);
  bool found = true;
  EXPECT_NO_THROW(found = plugin.GetTransform("base_link", latest, transform, false));
  EXPECT_FALSE(found);
}

/// A TestPlugin with the TF buffer that Mapviz gives its plugins, which,
/// like Mapviz's, says it is filled by a thread of its own, so lookups with
/// a timeout wait for it.
class BufferedPlugin : public TestPlugin
{
public:
  BufferedPlugin()
  : buffer(std::make_shared<tf2_ros::Buffer>(g_node->get_clock()))
  {
    buffer->setUsingDedicatedThread(true);
    SetNode(*g_node);
    tf_buf_ = buffer;
    tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(g_node, buffer);
    initialized_ = true;
    SetTargetFrame("map");
  }

  void AddTransform(const std::string & parent, const std::string & child)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = parent;
    tf.child_frame_id = child;
    tf.transform.rotation.w = 1.0;
    buffer->setTransform(tf, "test_mapviz_plugin", true);
  }

  swri_transform_util::TransformManagerPtr tf_manager() const {return tf_manager_;}

  std::shared_ptr<tf2_ros::Buffer> buffer;
};

TEST(GetTransform, DoesNotWaitForFramesTfCannotConnect)
{
  // TransformManager waited 100 ms for each lookup between two frames TF
  // has but can't connect yet, on the GUI thread: a MarkerArray of 200
  // markers in such a frame froze the GUI for 20 s.
  BufferedPlugin plugin;
  plugin.AddTransform("map", "world");
  plugin.AddTransform("odom", "base_link");

  const int lookups = 20;
  swri_transform_util::Transform transform;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < lookups; ++i) {
    EXPECT_FALSE(plugin.GetTransform("base_link", g_node->now(), transform));
    EXPECT_FALSE(plugin.GetTransform("base_link", g_node->now(), transform, false));
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  // Waiting took 8 s: 100 ms a lookup, and a stamped lookup that fails
  // looks the latest transform up as well.
  EXPECT_LT(elapsed, std::chrono::seconds(1));

  // Once the frames are connected, the same lookups succeed.
  plugin.AddTransform("map", "odom");
  EXPECT_TRUE(plugin.GetTransform("base_link", g_node->now(), transform));
  EXPECT_TRUE(plugin.GetTransform("/base_link", g_node->now(), transform));
}

TEST(GetTransform, QuicklyGivesUpOnFramesInALoop)
{
  // When the source frame was in a TF loop, tf2 wrote every frame it had
  // into an error message that GetTransform() never read, once per lookup:
  // a MarkerArray in such a frame froze the GUI.
  BufferedPlugin plugin;
  plugin.AddTransform("map", "world");
  for (int i = 0; i < 200000; ++i) {
    plugin.AddTransform("world", "frame_" + std::to_string(i));
  }
  plugin.AddTransform("loop_a", "loop_b");
  plugin.AddTransform("loop_b", "loop_a");

  // Without the fix, these lookups took about 8 s; with it, under 0.5 s.
  const int lookups = 100;
  swri_transform_util::Transform transform;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < lookups; ++i) {
    EXPECT_FALSE(plugin.GetTransform("loop_a", g_node->now(), transform));
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_LT(elapsed, std::chrono::seconds(2));
}

TEST(GetTransform, LeavesOtherLookupsToTheTransformManager)
{
  // A frame to itself, and frames TF doesn't have, are TransformManager's to
  // answer, as before.
  BufferedPlugin plugin;
  swri_transform_util::Transform transform;
  EXPECT_TRUE(plugin.GetTransform("map", g_node->now(), transform));
  EXPECT_FALSE(plugin.GetTransform("not_a_frame", g_node->now(), transform));
}

TEST(GetTransform, DoesNotWaitForAFrameNamedWgs84ThatTfCannotConnect)
{
  // A frame named wgs84 that is in TF is looked up in TF.  Plugins that
  // went to the TransformManager directly, such as Plan Route, waited 100 ms
  // for each such lookup on the GUI thread.
  BufferedPlugin plugin;
  plugin.AddTransform("map", "world");
  plugin.AddTransform("gps_root", "wgs84");

  const int lookups = 20;
  swri_transform_util::Transform transform;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < lookups; ++i) {
    EXPECT_FALSE(plugin.GetTransformWithoutWaiting("map", "wgs84", transform));
    EXPECT_FALSE(plugin.GetTransformWithoutWaiting("wgs84", "map", transform));
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));

  plugin.AddTransform("world", "gps_root");
  EXPECT_TRUE(plugin.GetTransformWithoutWaiting("map", "wgs84", transform));
  EXPECT_TRUE(plugin.GetTransformWithoutWaiting("map", "map", transform));
}

TEST(GetTransform, DoesNotWaitForWgs84WhenTfCannotReachTheLocalXyOrigin)
{
  // A frame that isn't in TF, such as wgs84, is looked up through the frame
  // of the local XY origin, and TransformManager waited for TF to connect
  // that frame each time.
  BufferedPlugin plugin;
  plugin.AddTransform("map", "world");
  plugin.AddTransform("origin_root", "origin");

  rclcpp::QoS latched(1);
  latched.transient_local();
  auto origin_publisher =
    g_node->create_publisher<geometry_msgs::msg::PoseStamped>("/local_xy_origin", latched);
  geometry_msgs::msg::PoseStamped origin;
  origin.header.frame_id = "origin";
  origin.pose.position.x = -97.0;
  origin.pose.position.y = 29.0;
  origin.pose.orientation.w = 1.0;
  origin_publisher->publish(origin);
  const auto & local_xy = plugin.tf_manager()->LocalXyUtil();
  {
    // The other tests share g_node, so it can't stay in this executor.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(g_node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!local_xy->Initialized() && std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
    }
  }
  origin_publisher.reset();
  ASSERT_TRUE(local_xy->Initialized());

  // Without the fix, these lookups took about 2 s.
  const int lookups = 50;
  swri_transform_util::Transform transform;
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < lookups; ++i) {
    EXPECT_FALSE(plugin.GetTransform("wgs84", g_node->now(), transform));
    EXPECT_FALSE(plugin.GetTransformWithoutWaiting("wgs84", "map", transform));
  }
  EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::milliseconds(500));

  plugin.AddTransform("world", "origin_root");
  EXPECT_TRUE(plugin.GetTransformWithoutWaiting("map", "wgs84", transform));
  EXPECT_TRUE(plugin.GetTransformWithoutWaiting("wgs84", "map", transform));
}

TEST(Subscribe, AppliesEveryQosField)
{
  TestPlugin plugin;
  plugin.SetNode(*g_node);

  rmw_qos_profile_t requested = NonDefaultQos();
  // KEEP_ALL makes the middleware ignore depth; use KEEP_LAST so depth is
  // checked too.
  requested.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub;
  plugin.Subscribe<std_msgs::msg::String>(
    "/test_mapviz_plugin/qos", requested, sub,
    [](std_msgs::msg::String::ConstSharedPtr) {});
  ASSERT_TRUE(sub);

  // Before #826 only history and depth reached the subscription, so it came
  // up reliable and volatile whatever the user chose.
  ExpectSameQos(requested, sub->get_actual_qos().get_rmw_qos_profile());
}

TEST(Subscribe, ReportsWhatAMessageHandlerThrows)
{
  // In rqt, nothing else catches it, so it ended rqt (#1368).
  using std_msgs::msg::String;
  ThrowingPlugin plugin;
  plugin.SetNode(*g_node);
  int handled = 0;
  int handled_decoded = 0;
  rclcpp::Subscription<String>::SharedPtr sub;
  rclcpp::Subscription<String>::SharedPtr decoded_sub;
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  plugin.Subscribe<String>(
    "/test_mapviz_plugin/throw", qos, sub,
    [&handled](String::ConstSharedPtr msg) {
      handled++;
      throw std::runtime_error("bad " + msg->data);
    });
  plugin.Subscribe<String, std::string>(
    "/test_mapviz_plugin/throw", qos, decoded_sub,
    +[](const String::ConstSharedPtr & msg) {return "decoded " + msg->data;},
    [&handled_decoded](std::shared_ptr<std::string> text) {
      handled_decoded++;
      throw std::runtime_error("bad " + *text);
    });

  const auto publisher = g_node->create_publisher<String>(
    "/test_mapviz_plugin/throw", rclcpp::QoS(5).transient_local());
  String message;
  message.data = "message";
  publisher->publish(message);
  publisher->publish(message);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(g_node);
  for (int i = 0; i < 1000 && (handled < 2 || handled_decoded < 2); i++) {
    executor.spin_some();
    ASSERT_NO_THROW(QCoreApplication::processEvents());
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  // The messages after one that throws are handled too.
  EXPECT_EQ(2, handled);
  EXPECT_EQ(2, handled_decoded);
  const std::string error = "Error while handling a message: bad ";
  EXPECT_EQ(2, std::count(plugin.errors.begin(), plugin.errors.end(), error + "message"));
  EXPECT_EQ(
    2, std::count(plugin.errors.begin(), plugin.errors.end(), error + "decoded message"));
}

TEST(TrimString, RemovesLeadingAndTrailingWhitespace)
{
  TestPlugin plugin;

  EXPECT_EQ("abc", plugin.TrimString("  abc  "));
  EXPECT_EQ("abc", plugin.TrimString("\t\nabc\r\n"));
  EXPECT_EQ("abc", plugin.TrimString("abc"));
}

TEST(TrimString, KeepsInteriorWhitespace)
{
  TestPlugin plugin;

  // Tile source names such as "OSM Basemap" are trimmed before they are saved
  // (see #858).
  EXPECT_EQ("OSM Basemap", plugin.TrimString(" OSM Basemap "));
  EXPECT_EQ("a  b\tc", plugin.TrimString("a  b\tc"));
}

TEST(TrimString, KeepsUtf8Characters)
{
  TestPlugin plugin;

  // These end in the bytes 0x85 and 0xa0, which are spaces in Latin-1.
  EXPECT_EQ("\u00c5", plugin.TrimString(" \u00c5 "));
  EXPECT_EQ("\u00e0", plugin.TrimString(" \u00e0 "));
}

TEST(TrimString, HandlesEmptyAndBlankStrings)
{
  TestPlugin plugin;

  EXPECT_EQ("", plugin.TrimString(""));
  EXPECT_EQ("", plugin.TrimString(" "));
  EXPECT_EQ("", plugin.TrimString(" \t\n "));
  EXPECT_EQ("x", plugin.TrimString(" x"));
  EXPECT_EQ("x", plugin.TrimString("x "));
}

TEST(DrawAndPaint, TransformsOncePerFrame)
{
  // Painting used to transform again right after drawing had (#1026).
  CountingPlugin plugin;
  Frame(plugin);
  EXPECT_EQ(1, plugin.transforms);
  Frame(plugin);
  EXPECT_EQ(2, plugin.transforms);
}

TEST(DrawAndPaint, PaintingAloneStillTransforms)
{
  CountingPlugin plugin;
  QImage image(4, 4, QImage::Format_ARGB32);
  QPainter painter(&image);
  plugin.PaintPlugin(&painter, 0.0, 0.0, 1.0);
  plugin.PaintPlugin(&painter, 0.0, 0.0, 1.0);
  EXPECT_EQ(2, plugin.transforms);
}

TEST(DrawAndPaint, ReportsWhatADisplayThrows)
{
  // It ended rqt, and on its own mapviz didn't draw the other displays (#1368).
  ThrowingPlugin plugin;
  ASSERT_NO_THROW(Frame(plugin));
  EXPECT_EQ(
    (std::vector<std::string>{
    "Error while drawing: no drawing", "Error while painting: no painting"}),
    plugin.errors);

  plugin.errors.clear();
  plugin.transform_throws = true;
  ASSERT_NO_THROW(plugin.SetTargetFrame("map"));
  ASSERT_NO_THROW(Frame(plugin));
  EXPECT_EQ(
    (std::vector<std::string>{
    "Error while changing the target frame: no transform",
    "Error while drawing: no transform", "Error while painting: no transform"}),
    plugin.errors);
}

/// Exposes the protected MessageTime() helper.
class StampedPlugin : public mapviz::MapvizPlugin
{
public:
  using mapviz::MapvizPlugin::MessageTime;
};

TEST(TopicSource, FindsNothingAfterAShutdown)
{
  // Listing topics used to throw, which logged an error when a display's
  // timer went off between Ctrl-C and mapviz closing.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>(
    "test_topic_source", rclcpp::NodeOptions().context(context));
  TestPlugin plugin;
  plugin.SetNode(*node);
  const mapviz::TopicSource source = plugin.TopicSource();
  EXPECT_FALSE(source.topics().empty());
  EXPECT_FALSE(source.services().empty());

  context->shutdown("test");
  EXPECT_TRUE(source.topics().empty());
  EXPECT_TRUE(source.services().empty());
}

TEST(TopicSource, ResolvesTopicNames)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>(
    "test_topic_source", "robot",
    rclcpp::NodeOptions().context(context).arguments(
      {"--ros-args", "--remap", "gps:=/front/gps"}));
  TestPlugin plugin;
  plugin.SetNode(*node);
  const mapviz::TopicSource source = plugin.TopicSource();
  EXPECT_EQ("/fix", source.resolve_topic("/fix"));
  EXPECT_EQ("/robot/fix", source.resolve_topic("fix"));
  EXPECT_EQ("/front/gps", source.resolve_topic("gps"));
  EXPECT_EQ("", source.resolve_topic("not a topic"));
  context->shutdown("test");
}

TEST(MessageTime, KeepsAnOrdinaryStamp)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 1700000000;
  stamp.nanosec = 5;
  const rclcpp::Time time = StampedPlugin::MessageTime(stamp);
  EXPECT_EQ(1700000000000000005, time.nanoseconds());
  EXPECT_EQ(RCL_ROS_TIME, time.get_clock_type());
}

TEST(MessageTime, GivesTimeZeroForANegativeStamp)
{
  // rclcpp::Time throws for a time before the epoch, and plugins converting a
  // message's stamp let that end mapviz.
  for (const int32_t sec : {-1, std::numeric_limits<int32_t>::min()}) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = sec;
    stamp.nanosec = 999999999;
    rclcpp::Time time;
    ASSERT_NO_THROW(time = StampedPlugin::MessageTime(stamp)) << sec;
    EXPECT_EQ(0, time.nanoseconds()) << sec;
    EXPECT_EQ(RCL_ROS_TIME, time.get_clock_type()) << sec;
  }
}

int main(int argc, char ** argv)
{
  // MapvizPlugin is a QObject, and Subscribe() hands messages to the Qt event
  // loop, so an application object has to exist.
  QCoreApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_mapviz_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
