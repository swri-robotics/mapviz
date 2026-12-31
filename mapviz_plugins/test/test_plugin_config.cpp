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
#include <QChar>
#include <QCheckBox>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFont>
#include <QImage>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QLocale>
#include <QMetaObject>
#include <QOpenGLWidget>
#include <QPainter>
#include <QRect>
#include <QRgb>
#include <QStaticText>
#include <QString>
#include <QWidget>
#include <Qt>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <ostream>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <gps_msgs/msg/gps_fix.hpp>
#include <gps_msgs/msg/gps_status.hpp>
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
#include <gps_msgs/msg/gnss_fix.hpp>
#include <gps_msgs/msg/gnss_status.hpp>
#endif
#include <marti_common_msgs/msg/float32_stamped.hpp>
#include <marti_common_msgs/msg/string_stamped.hpp>
#include <marti_visualization_msgs/msg/textured_marker.hpp>
#include <marti_visualization_msgs/msg/textured_marker_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
#include <mapviz_plugins/attitude_indicator_plugin.hpp>
#include <mapviz_plugins/disparity_plugin.hpp>
#include <mapviz_plugins/draw_marker_plugin.hpp>
#include <mapviz_plugins/draw_polygon_plugin.hpp>
#include <mapviz_plugins/float_plugin.hpp>
#include <mapviz_plugins/gps_plugin.hpp>
#include <mapviz_plugins/image_plugin.hpp>
#include <mapviz_plugins/laserscan_plugin.hpp>
#include <mapviz_plugins/marker_plugin.hpp>
#include <mapviz_plugins/measuring_plugin.hpp>
#include <mapviz_plugins/navsat_plugin.hpp>
#include <mapviz_plugins/occupancy_grid_plugin.hpp>
#include <mapviz_plugins/odometry_plugin.hpp>
#include <mapviz_plugins/path_plugin.hpp>
#include <mapviz_plugins/point_click_publisher_plugin.hpp>
#include <mapviz_plugins/pointcloud2_plugin.hpp>
#include <mapviz_plugins/pose_plugin.hpp>
#include <mapviz_plugins/robot_model_plugin.hpp>
#include <mapviz_plugins/route_plugin.hpp>
#include <mapviz_plugins/speedometer_plugin.hpp>
#include <mapviz_plugins/string_plugin.hpp>
#include <mapviz_plugins/textured_marker_plugin.hpp>
#include <mapviz_plugins/tf_frame_plugin.hpp>
#include "ui_measuring_config.h"  // NOLINT(build/include_subdir)
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/read_setting.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
// IWYU pragma: no_include <compare>

namespace
{
/// Shared by every test.  Plugins subscribe while loading their config, so
/// they need a node just as they get one from Mapviz::CreateNewDisplay(),
/// which calls SetNode() before LoadConfigPlugin().
rclcpp::Node::SharedPtr g_node;

/// Stands in for the map canvas.  It is never shown, so no OpenGL context is
/// needed; plugins only ask it to repaint.
std::unique_ptr<QOpenGLWidget> g_canvas;

/// PointCloud2Plugin repaints while loading its config, which needs the
/// canvas that Initialize() normally provides.  Initialize() also needs an
/// OpenGL context, so hand the canvas over directly.
class CanvasPointCloud2Plugin : public mapviz_plugins::PointCloud2Plugin
{
public:
  CanvasPointCloud2Plugin() {canvas_ = g_canvas.get();}
};

/// Round trips a plugin's configuration the way mapviz does when a config
/// file is opened and then saved again.
YAML::Node SaveAfterLoading(mapviz::MapvizPlugin & plugin, const std::string & yaml)
{
  plugin.LoadConfigPlugin(YAML::Load(yaml), "");

  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;

  return YAML::Load(emitter.c_str());
}

/// Loads a config that sets a single topic key, the same path mapviz takes
/// when a config file is opened.
void LoadTopic(mapviz::MapvizPlugin & plugin, const std::string & key, const std::string & topic)
{
  YAML::Node node;
  node[key] = topic;
  plugin.LoadConfigPlugin(node, "");
}

/// Subscriptions show up in the ROS graph asynchronously on some middleware,
/// and some plugins subscribe from a Qt timer, so poll briefly before deciding.
::testing::AssertionResult HasSubscribers(const std::string & topic)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (g_node->count_subscribers(topic) == 0) {
    if (std::chrono::steady_clock::now() > deadline) {
      return ::testing::AssertionFailure() << "no subscribers on " << topic;
    }
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return ::testing::AssertionSuccess();
}

::testing::AssertionResult HasNoSubscribers(const std::string & topic)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  size_t count = 0;
  while ((count = g_node->count_subscribers(topic)) != 0) {
    if (std::chrono::steady_clock::now() > deadline) {
      return ::testing::AssertionFailure() << count << " subscriber(s) left on " << topic;
    }
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return ::testing::AssertionSuccess();
}

struct TopicCase
{
  std::string name;
  std::string key;
  std::function<std::unique_ptr<mapviz::MapvizPlugin>()> create;
  /// Set for plugins that accept several message types and pick one from the
  /// topic's publishers, so they only subscribe once something is publishing.
  std::function<rclcpp::PublisherBase::SharedPtr(const std::string &)> advertise;
  /// What the plugin puts in front of the QoS keys it saves for this topic.
  std::string qos_prefix;
};

template<typename PluginT>
TopicCase Case(
  const std::string & name, const std::string & key = "topic",
  const std::string & qos_prefix = "")
{
  return {name, key, [] {return std::make_unique<PluginT>();}, nullptr, qos_prefix};
}

template<typename PluginT, typename MsgT>
TopicCase AdvertisedCase(const std::string & name)
{
  return {
    name, "topic",
    [] {return std::make_unique<PluginT>();},
    [](const std::string & topic) {return g_node->create_publisher<MsgT>(topic, 1);},
    ""};
}

void PrintTo(const TopicCase & topic_case, std::ostream * os)
{
  *os << topic_case.name;
}
}  // namespace

/// Loads @p font into a new @p PluginT and reads back the font it saves.
template<typename PluginT>
QFont FontAfterLoading(const std::string & font)
{
  PluginT plugin;
  plugin.SetNode(*g_node);
  YAML::Node saved = SaveAfterLoading(plugin, "font: '" + font + "'\n");
  QFont loaded;
  loaded.fromString(QString::fromStdString(saved["font"].as<std::string>()));
  return loaded;
}

TEST(FontConfig, LoadsFontsSavedByEitherQtVersion)
{
  // Qt 5 couldn't read fonts saved by Qt 6, so configs moved from a Qt 6
  // distro to a Qt 5 one lost their fonts.
  for (const std::string font : {
    "Monospace,26,-1,5,50,0,0,0,0,0",
    "Monospace,26,-1,5,400,0,0,0,0,0,0,0,0,0,0,1"})
  {
    const QFont float_font = FontAfterLoading<mapviz_plugins::FloatPlugin>(font);
    EXPECT_EQ("Monospace", float_font.family()) << "float: " << font;
    EXPECT_EQ(26, float_font.pointSize()) << "float: " << font;

    // The string plugin keeps its own font size.
    const QFont string_font = FontAfterLoading<mapviz_plugins::StringPlugin>(font);
    EXPECT_EQ("Monospace", string_font.family()) << "string: " << font;
  }
}

TEST(SpeedometerConfig, RoundTripsSettings)
{
  mapviz_plugins::SpeedometerPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(
    plugin,
    "topic: /vehicle/odom\n"
    "max_speed: 33.5\n"
    "color: '#ff00ff'\n"
    "x: 40\n"
    "y: 55\n"
    "width: 180\n"
    "height: 190\n");

  EXPECT_EQ("/vehicle/odom", saved["topic"].as<std::string>());
  EXPECT_DOUBLE_EQ(33.5, saved["max_speed"].as<double>());
  EXPECT_EQ("#ff00ff", saved["color"].as<std::string>());
  EXPECT_EQ(40, saved["x"].as<int>());
  EXPECT_EQ(55, saved["y"].as<int>());
  EXPECT_EQ(180, saved["width"].as<int>());
  EXPECT_EQ(190, saved["height"].as<int>());
}

namespace
{
/// Loads x, y, width and height from @p place and checks that the window's
/// place and size were moved into range.  The attitude indicator negated
/// a height of INT_MIN while drawing, and a width of 0 divided by zero
/// when the window was then resized.
void ExpectPlaceInRange(mapviz::MapvizPlugin & plugin, const std::string & place)
{
  SCOPED_TRACE(place);
  const YAML::Node saved = SaveAfterLoading(plugin, place);
  for (const char * key : {"x", "y"}) {
    EXPECT_LE(std::abs(saved[key].as<int64_t>()), 1 << 16) << key;
  }
  for (const char * key : {"width", "height"}) {
    EXPECT_GE(saved[key].as<int64_t>(), 10) << key;
    EXPECT_LE(saved[key].as<int64_t>(), 1 << 16) << key;
  }
}

const char * const kPlacesOutOfRange[] = {
  "{x: 0, y: 0, width: 100, height: -2147483648}",
  "{x: 0, y: 0, width: -2147483648, height: 100}",
  "{x: 0, y: 0, width: 0, height: 0}",
  "{x: 0, y: 0, width: -5, height: -5}",
  "{x: 2147483647, y: 2147483647, width: 2147483647, height: 2147483647}",
  "{x: -2147483648, y: -2147483648, width: 100, height: 100}",
};
}  // namespace

TEST(AttitudeIndicatorConfig, MovesAPlaceOutOfRangeIntoRange)
{
  for (const char * place : kPlacesOutOfRange) {
    mapviz_plugins::AttitudeIndicatorPlugin plugin;
    plugin.SetNode(*g_node);
    ExpectPlaceInRange(plugin, place);
  }
}

TEST(SpeedometerConfig, MovesAPlaceOutOfRangeIntoRange)
{
  for (const char * place : kPlacesOutOfRange) {
    mapviz_plugins::SpeedometerPlugin plugin;
    plugin.SetNode(*g_node);
    ExpectPlaceInRange(plugin, place);
  }
}

TEST(AttitudeIndicatorConfig, KeepsAPlaceInRange)
{
  mapviz_plugins::AttitudeIndicatorPlugin plugin;
  plugin.SetNode(*g_node);
  const YAML::Node saved =
    SaveAfterLoading(plugin, "{x: -20, y: 30, width: 10, height: 400}");
  EXPECT_EQ(-20, saved["x"].as<int>());
  EXPECT_EQ(30, saved["y"].as<int>());
  EXPECT_EQ(10, saved["width"].as<int>());
  EXPECT_EQ(400, saved["height"].as<int>());
}

TEST(SpeedometerConfig, SupportsPainting)
{
  // The dial is drawn entirely in Paint(), which MapCanvas skips for plugins
  // that don't support painting.
  mapviz_plugins::SpeedometerPlugin plugin;
  EXPECT_TRUE(plugin.SupportsPainting());
}

namespace
{
/// Paints @p plugin onto a transparent image, the way MapCanvas paints it
/// onto the map.
QImage PaintOntoImage(mapviz::MapvizPlugin & plugin)
{
  QImage image(300, 300, QImage::Format_ARGB32);
  image.fill(Qt::transparent);
  {
    QPainter painter(&image);
    plugin.PaintPlugin(&painter, 0.0, 0.0, 1.0);
  }
  return image;
}

/// The bounding box of the pixels drawn on @p image; empty if none were.
QRect DrawnArea(const QImage & image)
{
  QRect area;
  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      if (qAlpha(image.pixel(x, y)) != 0) {
        area |= QRect(x, y, 1, 1);
      }
    }
  }
  return area;
}

/// Places text plugins' text 40 pixels from the left and 50 from the top.
const char kTextPlacement[] =
  "anchor: top left\n"
  "units: pixels\n"
  "offset_x: 40\n"
  "offset_y: 50\n";

/// Checks that text placed with kTextPlacement was drawn, starting near its
/// offset.  The glyphs start a little right of and below the point the text is
/// anchored at, so allow some slack there.
void ExpectTextAtPlacement(const QRect & area)
{
  ASSERT_FALSE(area.isEmpty()) << "no text was drawn";
  EXPECT_GE(area.left(), 40);
  EXPECT_LT(area.left(), 50);
  EXPECT_GE(area.top(), 50);
  EXPECT_LT(area.top(), 70);
}
}  // namespace

TEST(SpeedometerPaint, PaintsTheDialInsideItsRect)
{
  mapviz_plugins::SpeedometerPlugin plugin;
  plugin.SetNode(*g_node);
  SaveAfterLoading(plugin, "x: 50\ny: 60\nwidth: 100\nheight: 120\n");
  ASSERT_TRUE(plugin.Initialize(g_canvas.get()));

  const QRect area = DrawnArea(PaintOntoImage(plugin));
  plugin.Shutdown();

  EXPECT_FALSE(area.isEmpty()) << "the dial drew nothing";
  EXPECT_TRUE(QRect(50, 60, 100, 120).contains(area)) << "the dial drew outside its rect";
}

namespace mapviz_plugins
{
class StringTextReader
{
public:
  static QString Shown(const StringPlugin & plugin) {return plugin.message_.text();}
};
}  // namespace mapviz_plugins

/// A String display whose shown text can be read back.
class TextShowingStringPlugin : public mapviz_plugins::StringPlugin
{
public:
  QString Shown() const {return mapviz_plugins::StringTextReader::Shown(*this);}
};

TEST(StringText, ShowsTheStartOfALongMessage)
{
  // Qt lays out the whole text on the GUI thread; a 2 MB message kept mapviz
  // busy for minutes and took gigabytes.
  TextShowingStringPlugin plugin;
  plugin.SetText(QString(8192, QChar('x')));

  const QString shown = plugin.Shown();
  ASSERT_EQ(4097, shown.size());
  EXPECT_EQ(QString(4096, QChar('x')), shown.left(4096));
  EXPECT_EQ(QChar(0x2026), shown.back());
}

TEST(StringText, ShowsAShortMessageWhole)
{
  TextShowingStringPlugin plugin;
  plugin.SetText(QString(8192, QChar('x')));
  plugin.SetText(QString(4096, QChar('y')));
  EXPECT_EQ(QString(4096, QChar('y')), plugin.Shown());
}

TEST(StringText, DoesNotSplitACharacterWhenCutting)
{
  // U+1F5FA (a world map) takes two UTF-16 units, here the 4096th and 4097th.
  TextShowingStringPlugin plugin;
  plugin.SetText(QString(4095, QChar('x')) + QString::fromUcs4(U"\U0001F5FA") + "tail");
  EXPECT_EQ(QString(4095, QChar('x')) + QChar(0x2026), plugin.Shown());
}

TEST(StringText, CutsALongMessageBetweenItsLines)
{
  // A Windows line break counts as one character and isn't split.
  TextShowingStringPlugin plugin;
  plugin.SetText(QString(4095, QChar('x')) + "\r\ntail");
  EXPECT_EQ(
    QString(4095, QChar('x')) + QChar(QChar::LineSeparator) + QChar(0x2026), plugin.Shown());
}

TEST(StringPaint, PaintsTextAtItsOffset)
{
  mapviz_plugins::StringPlugin plugin;
  plugin.SetNode(*g_node);
  SaveAfterLoading(plugin, kTextPlacement);
  ASSERT_TRUE(plugin.Initialize(g_canvas.get()));

  EXPECT_TRUE(DrawnArea(PaintOntoImage(plugin)).isEmpty())
    << "drew text before any was received";

  plugin.SetText("Mapviz");
  ExpectTextAtPlacement(DrawnArea(PaintOntoImage(plugin)));
}

namespace
{
/// Publishes @p value on @p topic until @p plugin, which has to show it, draws
/// something.  Returns where.
QRect DrawnAfterReceiving(
  mapviz_plugins::FloatPlugin & plugin, const std::string & topic, double value)
{
  auto pub = g_node->create_publisher<std_msgs::msg::Float64>(topic, 1);
  // Nothing else spins the node in this test.  Spinning it here runs the
  // subscription, which hands the value to the GUI thread for
  // processEvents() to deliver.  Publish until the value shows up, since the
  // first messages can arrive before the subscription is matched.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(g_node);
  std_msgs::msg::Float64 msg;
  msg.data = value;
  QRect area;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(6);
  while (area.isEmpty() && std::chrono::steady_clock::now() < deadline) {
    pub->publish(msg);
    executor.spin_some();
    QCoreApplication::processEvents();
    area = DrawnArea(PaintOntoImage(plugin));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  executor.remove_node(g_node);
  return area;
}

/// Checks that each anchor's text moves by the offsets: away from the edges it
/// is anchored to, and right and down from the center, as an image does.
/// @p plugin has to have text to draw.
void ExpectOffsetsToMoveText(mapviz::MapvizPlugin & plugin)
{
  struct AnchorCase
  {
    std::string name;
    int x;
    int y;
  };
  // Offsets from the center were ignored (#1262).
  for (const AnchorCase & anchor : std::vector<AnchorCase>{
      {"top left", 20, 30}, {"top center", 20, 30}, {"top right", -20, 30},
      {"center left", 20, 30}, {"center", 20, 30}, {"center right", -20, 30},
      {"bottom left", 20, -30}, {"bottom center", 20, -30}, {"bottom right", -20, -30}})
  {
    SCOPED_TRACE(anchor.name);
    const std::string config = "anchor: " + anchor.name + "\nunits: pixels\n";
    // Start away from the edges of the image, so that no glyph is cut off.
    plugin.LoadConfigPlugin(YAML::Load(config + "offset_x: 10\noffset_y: 10\n"), "");
    const QRect before = DrawnArea(PaintOntoImage(plugin));
    plugin.LoadConfigPlugin(YAML::Load(config + "offset_x: 30\noffset_y: 40\n"), "");
    const QRect after = DrawnArea(PaintOntoImage(plugin));

    ASSERT_FALSE(before.isEmpty()) << "no text was drawn";
    EXPECT_EQ(anchor.x, after.left() - before.left());
    EXPECT_EQ(anchor.y, after.top() - before.top());
    EXPECT_EQ(before.size(), after.size());
  }
}

/// Stands in for a map canvas the size of the image PaintOntoImage() uses.
std::unique_ptr<QOpenGLWidget> ImageSizedCanvas()
{
  auto canvas = std::make_unique<QOpenGLWidget>();
  canvas->resize(300, 300);
  return canvas;
}
}  // namespace

TEST(StringPaint, MovesTextByItsOffsetsFromEveryAnchor)
{
  const auto canvas = ImageSizedCanvas();
  mapviz_plugins::StringPlugin plugin;
  plugin.SetNode(*g_node);
  ASSERT_TRUE(plugin.Initialize(canvas.get()));
  plugin.SetText("Mapviz");
  ExpectOffsetsToMoveText(plugin);

  // Percentages of the canvas's size, from the center too.
  plugin.LoadConfigPlugin(
    YAML::Load("anchor: center\nunits: percent\noffset_x: 0\noffset_y: 0\n"), "");
  const QRect before = DrawnArea(PaintOntoImage(plugin));
  plugin.LoadConfigPlugin(YAML::Load("offset_x: 10\noffset_y: 20\n"), "");
  const QRect after = DrawnArea(PaintOntoImage(plugin));
  EXPECT_EQ(before.translated(30, 60), after);
}

TEST(StringPaint, ShowsHtmlTagsAsText)
{
  // Text with a real HTML tag was formatted, without the tag (#1262).
  const auto canvas = ImageSizedCanvas();
  mapviz_plugins::StringPlugin plugin;
  plugin.SetNode(*g_node);
  ASSERT_TRUE(plugin.Initialize(canvas.get()));

  plugin.SetText("xxx");
  const int without_tags = DrawnArea(PaintOntoImage(plugin)).width();
  plugin.SetText("<i>xxx</i>");
  const int with_tags = DrawnArea(PaintOntoImage(plugin)).width();
  EXPECT_GT(with_tags, 2 * without_tags);
}

TEST(StringPaint, StartsANewLineAtALineBreak)
{
  const auto canvas = ImageSizedCanvas();
  mapviz_plugins::StringPlugin plugin;
  plugin.SetNode(*g_node);
  ASSERT_TRUE(plugin.Initialize(canvas.get()));
  plugin.LoadConfigPlugin(YAML::Load("anchor: bottom left\noffset_x: 10\noffset_y: 10\n"), "");

  plugin.SetText("xxx");
  const QRect one_line = DrawnArea(PaintOntoImage(plugin));
  ASSERT_FALSE(one_line.isEmpty()) << "no text was drawn";

  // The lines used to be drawn one after the other (#1344).
  for (const QString text : {"xxx\nxxx", "xxx\r\nxxx"}) {
    SCOPED_TRACE(text.toStdString());
    plugin.SetText(text);
    const QRect two_lines = DrawnArea(PaintOntoImage(plugin));
    EXPECT_EQ(one_line.left(), two_lines.left());
    EXPECT_EQ(one_line.width(), two_lines.width());
    EXPECT_EQ(one_line.bottom(), two_lines.bottom());
    EXPECT_GT(two_lines.height(), 2 * one_line.height());
  }

  // One at the end only ends the last line.  An empty line below it would move
  // the text up from the bottom.
  for (const QString text : {"xxx\n", "xxx\r\n"}) {
    SCOPED_TRACE(text.toStdString());
    plugin.SetText(text);
    EXPECT_EQ(one_line, DrawnArea(PaintOntoImage(plugin)));
  }
}

TEST(FloatPaint, PaintsTheValueAtItsOffset)
{
  const std::string topic = "/test_float_paint/value";
  mapviz_plugins::FloatPlugin plugin;
  plugin.SetNode(*g_node);
  SaveAfterLoading(plugin, "topic: " + topic + "\n" + kTextPlacement);
  ASSERT_TRUE(plugin.Initialize(g_canvas.get()));

  EXPECT_TRUE(DrawnArea(PaintOntoImage(plugin)).isEmpty())
    << "drew a value before any was received";

  ExpectTextAtPlacement(DrawnAfterReceiving(plugin, topic, 1.5));
}

TEST(FloatPaint, MovesTheValueByItsOffsetsFromEveryAnchor)
{
  const std::string topic = "/test_float_paint/anchors";
  const auto canvas = ImageSizedCanvas();
  mapviz_plugins::FloatPlugin plugin;
  plugin.SetNode(*g_node);
  LoadTopic(plugin, "topic", topic);
  ASSERT_TRUE(plugin.Initialize(canvas.get()));
  ASSERT_FALSE(DrawnAfterReceiving(plugin, topic, 1.5).isEmpty());

  ExpectOffsetsToMoveText(plugin);
}

TEST(FloatPaint, AppliesANewPostfixToTheLastValue)
{
  // A new postfix only showed up with the next message (#1262).
  const std::string topic = "/test_float_paint/postfix";
  const auto canvas = ImageSizedCanvas();
  mapviz_plugins::FloatPlugin plugin;
  plugin.SetNode(*g_node);
  LoadTopic(plugin, "topic", topic);
  ASSERT_TRUE(plugin.Initialize(canvas.get()));

  // Without a value there is nothing to add it to.
  plugin.LoadConfigPlugin(YAML::Load("postfix_text: x\n"), "");
  EXPECT_TRUE(DrawnArea(PaintOntoImage(plugin)).isEmpty());

  const int one_letter = DrawnAfterReceiving(plugin, topic, 1.5).width();
  ASSERT_GT(one_letter, 0);

  plugin.LoadConfigPlugin(YAML::Load("postfix_text: xxx\n"), "");
  const int three_letters = DrawnArea(PaintOntoImage(plugin)).width();
  EXPECT_GT(three_letters, one_letter);

  auto * field = plugin.GetConfigWidget(nullptr)->findChild<QLineEdit *>(QString("postfix"));
  ASSERT_NE(nullptr, field);
  field->setText("<i>xxx</i>");
  QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier, "\r");
  QCoreApplication::sendEvent(field, &enter);
  EXPECT_GT(DrawnArea(PaintOntoImage(plugin)).width(), three_letters + 3);
}

TEST(SpeedometerConfig, UsesDefaultMaxSpeedWhenUnset)
{
  mapviz_plugins::SpeedometerPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(plugin, "topic: /odom\n");

  EXPECT_DOUBLE_EQ(40.0, saved["max_speed"].as<double>());
}

TEST(SpeedometerConfig, ClampsOutOfRangeMaxSpeed)
{
  mapviz_plugins::SpeedometerPlugin plugin;
  plugin.SetNode(*g_node);

  // A hand edited config must not be able to push the dial outside the range
  // the config widget allows.
  EXPECT_DOUBLE_EQ(
    1000.0,
    SaveAfterLoading(plugin, "max_speed: 99999999\n")["max_speed"].as<double>());
  EXPECT_DOUBLE_EQ(
    0.1,
    SaveAfterLoading(plugin, "max_speed: -5\n")["max_speed"].as<double>());
}

TEST(DisparityConfig, RejectsSizesAndOffsetsThatAreNotInts)
{
  // These were read as doubles and converted to int, which is undefined
  // outside int's range and in practice gave the widget's minimum.
  for (const char * key : {"offset_x", "offset_y", "width", "height"}) {
    for (const char * value : {"1e308", "-1e308", ".inf", ".nan", "2147483648", "12.5"}) {
      SCOPED_TRACE(std::string(key) + ": " + value);
      mapviz_plugins::DisparityPlugin plugin;
      plugin.SetNode(*g_node);
      EXPECT_THROW(
        plugin.LoadConfigPlugin(YAML::Load(std::string(key) + ": " + value), ""),
        mapviz::UnreadableSettings);
    }
  }
}

TEST(DisparityConfig, ClampsSizesAndOffsetsToTheWidgetsRange)
{
  mapviz_plugins::DisparityPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(
    plugin, "offset_x: 2147483647\noffset_y: -5\nwidth: 2147483647\nheight: 0\n");

  EXPECT_EQ(2000, saved["offset_x"].as<int>());
  EXPECT_EQ(0, saved["offset_y"].as<int>());
  EXPECT_EQ(10000, saved["width"].as<int>());
  // A height of 0 stopped the canvas from being drawn (#1221).
  EXPECT_EQ(1, saved["height"].as<int>());
}

TEST(DisparityConfig, LimitsPercentagesTo100)
{
  mapviz_plugins::DisparityPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(plugin, "units: percent\nwidth: 2000\nheight: 40\n");
  EXPECT_EQ(100, saved["width"].as<int>());
  EXPECT_EQ(40, saved["height"].as<int>());

  saved = SaveAfterLoading(plugin, "units: pixels\nwidth: 320\nheight: 240\n");
  EXPECT_EQ(320, saved["width"].as<int>());
  EXPECT_EQ(240, saved["height"].as<int>());

  // Changing the units lowers sizes that are now too large.
  saved = SaveAfterLoading(plugin, "units: percent\n");
  EXPECT_EQ(100, saved["width"].as<int>());
  EXPECT_EQ(100, saved["height"].as<int>());
}

template<typename PluginType>
void ExpectBufferSizeReadAsAnInt()
{
  for (const char * value : {"1e308", "-1e308", ".nan", "2147483648", "12.5"}) {
    SCOPED_TRACE(value);
    PluginType plugin;
    plugin.SetNode(*g_node);
    EXPECT_THROW(
      plugin.LoadConfigPlugin(YAML::Load(std::string("buffer_size: ") + value), ""),
      mapviz::UnreadableSettings);
  }

  // The buffer keeps the size the widget shows, not the one in the config.
  PluginType plugin;
  plugin.SetNode(*g_node);
  const YAML::Node huge = SaveAfterLoading(plugin, "buffer_size: 2147483647\n");
  EXPECT_EQ(99999999, huge["buffer_size"].as<int>());
  const YAML::Node negative = SaveAfterLoading(plugin, "buffer_size: -5\n");
  EXPECT_EQ(0, negative["buffer_size"].as<int>());
  const YAML::Node normal = SaveAfterLoading(plugin, "buffer_size: 250\n");
  EXPECT_EQ(250, normal["buffer_size"].as<int>());
}

/// The position tolerance that @p plugin's config widget shows, or -1 if it
/// has none.
double PositionToleranceShown(mapviz::MapvizPlugin & plugin)
{
  for (const auto * box : plugin.GetConfigWidget(nullptr)->findChildren<QDoubleSpinBox *>()) {
    if (box->objectName() == "positiontolerance") {
      return box->value();
    }
  }
  return -1.0;
}

TEST(PointDrawingConfig, ShowsThePositionToleranceUsed)
{
  mapviz_plugins::GpsPlugin gps;
  mapviz_plugins::NavSatPlugin navsat;
  mapviz_plugins::OdometryPlugin odometry;
  mapviz_plugins::PosePlugin pose;
  mapviz_plugins::TfFramePlugin tf_frame;
  const std::vector<mapviz::MapvizPlugin *> plugins = {&gps, &navsat, &odometry, &pose, &tf_frame};
  for (mapviz::MapvizPlugin * plugin : plugins) {
    SCOPED_TRACE(plugin->metaObject()->className());
    plugin->SetNode(*g_node);

    // A new display showed a tolerance of 1, but added every point it received
    // until the value was edited (#1226).
    YAML::Node saved = SaveAfterLoading(*plugin, "{}");
    EXPECT_EQ(0.0, saved["position_tolerance"].as<double>());
    EXPECT_EQ(0.0, PositionToleranceShown(*plugin));

    saved = SaveAfterLoading(*plugin, "position_tolerance: 2.5");
    EXPECT_EQ(2.5, saved["position_tolerance"].as<double>());
    EXPECT_EQ(2.5, PositionToleranceShown(*plugin));
  }
}

TEST(GpsConfig, ReadsTheBufferSizeAsAnInt)
{
  ExpectBufferSizeReadAsAnInt<mapviz_plugins::GpsPlugin>();
}

TEST(TfFrameConfig, ReadsTheBufferSizeAsAnInt)
{
  ExpectBufferSizeReadAsAnInt<mapviz_plugins::TfFramePlugin>();
}

TEST(LaserScanConfig, SavesValueLimitsInAnyLocale)
{
  // Where the decimal separator is a comma, the limits used to be saved from
  // the spin boxes' text, which "1,50" made 0 (#1020).
  const QLocale original;
  QLocale::setDefault(QLocale(QLocale::German, QLocale::Germany));
  {
    mapviz_plugins::LaserScanPlugin plugin;
    plugin.SetNode(*g_node);
    YAML::Node saved = SaveAfterLoading(plugin, "value_min: 1.5\nvalue_max: 42.25\n");
    EXPECT_DOUBLE_EQ(1.5, saved["value_min"].as<double>());
    EXPECT_DOUBLE_EQ(42.25, saved["value_max"].as<double>());
  }
  QLocale::setDefault(original);
}

TEST(DrawMarkerConfig, RoundTripsSettings)
{
  mapviz_plugins::DrawMarkerPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(
    plugin,
    "frame: map\n"
    "topic: /drawn\n"
    "type: 2\n"
    "namespace: shapes\n"
    "id: 7\n"
    "color: '#00ffff'\n"
    "alpha: 0.5\n"
    "scale: 2.5\n");

  EXPECT_EQ("map", saved["frame"].as<std::string>());
  EXPECT_EQ("/drawn", saved["topic"].as<std::string>());
  EXPECT_EQ(2, saved["type"].as<int>());
  EXPECT_EQ("shapes", saved["namespace"].as<std::string>());
  EXPECT_EQ(7, saved["id"].as<int>());
  EXPECT_EQ("#00ffff", saved["color"].as<std::string>());
  EXPECT_DOUBLE_EQ(0.5, saved["alpha"].as<double>());
  EXPECT_DOUBLE_EQ(2.5, saved["scale"].as<double>());
}

TEST(DrawMarkerConfig, RoundTripsVertices)
{
  mapviz_plugins::DrawMarkerPlugin plugin;
  plugin.SetNode(*g_node);

  // Persisting the vertices is what lets a drawing outlive the session it was
  // made in, so the coordinates have to survive exactly.
  YAML::Node saved = SaveAfterLoading(
    plugin,
    "vertices:\n"
    "  - [1.5, -2.5]\n"
    "  - [3.0, 4.0]\n"
    "  - [-5.25, 6.125]\n");

  ASSERT_EQ(3u, saved["vertices"].size());
  EXPECT_DOUBLE_EQ(1.5, saved["vertices"][0][0].as<double>());
  EXPECT_DOUBLE_EQ(-2.5, saved["vertices"][0][1].as<double>());
  EXPECT_DOUBLE_EQ(3.0, saved["vertices"][1][0].as<double>());
  EXPECT_DOUBLE_EQ(4.0, saved["vertices"][1][1].as<double>());
  EXPECT_DOUBLE_EQ(-5.25, saved["vertices"][2][0].as<double>());
  EXPECT_DOUBLE_EQ(6.125, saved["vertices"][2][1].as<double>());
}

TEST(DrawMarkerConfig, HandlesConfigWithoutVertices)
{
  mapviz_plugins::DrawMarkerPlugin plugin;
  plugin.SetNode(*g_node);

  // Configs written before vertices were persisted have no such key.
  YAML::Node saved = SaveAfterLoading(plugin, "frame: map\n");

  ASSERT_TRUE(saved["vertices"]);
  EXPECT_EQ(0u, saved["vertices"].size());
}

TEST(DrawMarkerConfig, IgnoresMalformedVertices)
{
  mapviz_plugins::DrawMarkerPlugin plugin;
  plugin.SetNode(*g_node);

  // A vertex needs both coordinates; a short one is skipped rather than read
  // out of bounds.
  YAML::Node saved = SaveAfterLoading(
    plugin,
    "vertices:\n"
    "  - [1.0, 2.0]\n"
    "  - [3.0]\n"
    "  - [4.0, 5.0]\n");

  ASSERT_EQ(2u, saved["vertices"].size());
  EXPECT_DOUBLE_EQ(1.0, saved["vertices"][0][0].as<double>());
  EXPECT_DOUBLE_EQ(4.0, saved["vertices"][1][0].as<double>());
}

class TopicEditing : public ::testing::TestWithParam<TopicCase> {};

TEST_P(TopicEditing, FollowsTheConfiguredTopic)
{
  const TopicCase & topic_case = GetParam();
  const std::string first = "/test_topic_editing/" + topic_case.name + "/first";
  const std::string second = "/test_topic_editing/" + topic_case.name + "/second";

  rclcpp::PublisherBase::SharedPtr first_pub, second_pub;
  if (topic_case.advertise) {
    first_pub = topic_case.advertise(first);
    second_pub = topic_case.advertise(second);
  }

  std::unique_ptr<mapviz::MapvizPlugin> plugin = topic_case.create();
  plugin->SetNode(*g_node);

  LoadTopic(*plugin, topic_case.key, first);
  EXPECT_TRUE(HasSubscribers(first));

  // Changing the topic has to move the subscription, not add a second one or
  // leave the old one in place (#914, #918).
  LoadTopic(*plugin, topic_case.key, second);
  EXPECT_TRUE(HasSubscribers(second));
  EXPECT_TRUE(HasNoSubscribers(first));

  // Clearing the field unsubscribes.  rclcpp rejects an empty topic name, so
  // this must not reach create_subscription() (#913).
  EXPECT_NO_THROW(LoadTopic(*plugin, topic_case.key, ""));
  EXPECT_TRUE(HasNoSubscribers(second));

  // Entering the previous topic again has to subscribe again, even though it
  // matches what the plugin last subscribed to.
  LoadTopic(*plugin, topic_case.key, second);
  EXPECT_TRUE(HasSubscribers(second));

  // A name ROS rejects is reported instead of thrown, and drops the previous
  // subscription like any other change.
  EXPECT_NO_THROW(LoadTopic(*plugin, topic_case.key, "/test_topic_editing/not a topic"));
  EXPECT_TRUE(HasNoSubscribers(second));

  // Correcting it subscribes again.
  LoadTopic(*plugin, topic_case.key, second);
  EXPECT_TRUE(HasSubscribers(second));
}

/// Every plugin that subscribes to a topic named in its config, one case per
/// topic.
std::vector<TopicCase> TopicPlugins()
{
  return {
    AdvertisedCase<mapviz_plugins::AttitudeIndicatorPlugin, sensor_msgs::msg::Imu>(
      "attitude_indicator"),
    Case<mapviz_plugins::DisparityPlugin>("disparity"),
    AdvertisedCase<mapviz_plugins::FloatPlugin, std_msgs::msg::Float64>("float"),
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
    AdvertisedCase<mapviz_plugins::GpsPlugin, gps_msgs::msg::GNSSFix>("gnss"),
#endif
    AdvertisedCase<mapviz_plugins::GpsPlugin, gps_msgs::msg::GPSFix>("gps"),
    Case<mapviz_plugins::ImagePlugin>("image"),
    Case<mapviz_plugins::LaserScanPlugin>("laserscan"),
    AdvertisedCase<mapviz_plugins::MarkerPlugin, visualization_msgs::msg::Marker>("marker"),
    Case<mapviz_plugins::NavSatPlugin>("navsat"),
    Case<mapviz_plugins::OccupancyGridPlugin>("occupancy_grid"),
    Case<mapviz_plugins::OdometryPlugin>("odometry"),
    Case<mapviz_plugins::PathPlugin>("path"),
    Case<CanvasPointCloud2Plugin>("pointcloud2"),
    Case<mapviz_plugins::PosePlugin>("pose"),
    Case<mapviz_plugins::RobotModelPlugin>("robot_model"),
    Case<mapviz_plugins::RoutePlugin>("route", "topic", "route"),
    Case<mapviz_plugins::RoutePlugin>("route_position", "postopic", "position"),
    Case<mapviz_plugins::SpeedometerPlugin>("speedometer"),
    AdvertisedCase<mapviz_plugins::StringPlugin, std_msgs::msg::String>("string"),
    AdvertisedCase<
      mapviz_plugins::TexturedMarkerPlugin,
      marti_visualization_msgs::msg::TexturedMarker>("textured_marker")};
}

INSTANTIATE_TEST_SUITE_P(
  Plugins, TopicEditing,
  ::testing::ValuesIn(TopicPlugins()),
  [](const ::testing::TestParamInfo<TopicCase> & info) {return info.param.name;});

/// Waits for exactly one subscription on @p topic, with @p reliability.
::testing::AssertionResult SubscribedWith(
  const std::string & topic, rmw_qos_reliability_policy_t reliability)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (true) {
    const auto subscriptions = g_node->get_subscriptions_info_by_topic(topic);
    if (subscriptions.size() == 1 &&
      subscriptions[0].qos_profile().get_rmw_qos_profile().reliability == reliability)
    {
      return ::testing::AssertionSuccess();
    }
    if (std::chrono::steady_clock::now() > deadline) {
      auto failure = ::testing::AssertionFailure() <<
        subscriptions.size() << " subscription(s) on " << topic;
      for (const auto & subscription : subscriptions) {
        failure << ", reliability " <<
          static_cast<int>(subscription.qos_profile().get_rmw_qos_profile().reliability);
      }
      return failure;
    }
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

class QosEditing : public ::testing::TestWithParam<TopicCase> {};

TEST_P(QosEditing, FollowsTheConfiguredQos)
{
  const TopicCase & topic_case = GetParam();
  const std::string topic = "/test_qos_editing/" + topic_case.name;

  rclcpp::PublisherBase::SharedPtr pub;
  if (topic_case.advertise) {
    pub = topic_case.advertise(topic);
  }

  std::unique_ptr<mapviz::MapvizPlugin> plugin = topic_case.create();
  plugin->SetNode(*g_node);

  auto load = [&](rmw_qos_reliability_policy_t reliability) {
      YAML::Node node;
      node[topic_case.key] = topic;
      node[topic_case.qos_prefix + "qos_reliability"] = static_cast<int>(reliability);
      plugin->LoadConfigPlugin(node, "");
    };

  // The saved QoS has to be used for the first subscription.  Disparity used
  // to subscribe before loading it, and Pose always subscribed with the
  // default QoS (#1018).
  load(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  EXPECT_TRUE(SubscribedWith(topic, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT));

  // Loading a config that changes only the QoS, as the add_mapviz_display
  // service does for a display that already exists, has to resubscribe.
  // Plugins that loaded the QoS straight into the one they compare against
  // kept the old subscription (#1018).
  load(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_TRUE(SubscribedWith(topic, RMW_QOS_POLICY_RELIABILITY_RELIABLE));
}

INSTANTIATE_TEST_SUITE_P(
  Plugins, QosEditing,
  ::testing::ValuesIn(TopicPlugins()),
  [](const ::testing::TestParamInfo<TopicCase> & info) {return info.param.name;});

TEST(ImageQos, DefaultsToBestEffort)
{
  // Cameras usually publish best effort, which a reliable subscription
  // doesn't receive.
  const std::string topic = "/test_image_qos/camera";
  mapviz_plugins::ImagePlugin plugin;
  plugin.SetNode(*g_node);

  plugin.LoadConfigPlugin(YAML::Load("topic: " + topic + "\n"), "");
  EXPECT_TRUE(SubscribedWith(topic, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT));
}

TEST(MultiTypeTopics, SubscribesOnlyWithThePublishedType)
{
  const std::string topic = "/test_multi_type_topics/stamped_float";
  auto pub = g_node->create_publisher<marti_common_msgs::msg::Float32Stamped>(topic, 1);

  mapviz_plugins::FloatPlugin plugin;
  plugin.SetNode(*g_node);

  // Subscribing to the topic under every supported type makes Fast DDS throw
  // "incompatible type", so exactly one subscription, of the published type,
  // is expected.
  EXPECT_NO_THROW(LoadTopic(plugin, "topic", topic));
  ASSERT_TRUE(HasSubscribers(topic));
  EXPECT_EQ(1u, g_node->count_subscribers(topic));
}

TEST(MultiTypeTopics, SubscribesToStampedStrings)
{
  const std::string topic = "/test_multi_type_topics/stamped_string";
  auto pub = g_node->create_publisher<marti_common_msgs::msg::StringStamped>(topic, 1);

  mapviz_plugins::StringPlugin plugin;
  plugin.SetNode(*g_node);

  LoadTopic(plugin, "topic", topic);
  ASSERT_TRUE(HasSubscribers(topic));
  EXPECT_EQ(1u, g_node->count_subscribers(topic));
}

class LatePublisher : public ::testing::TestWithParam<TopicCase> {};

TEST_P(LatePublisher, SubscribesOnceAPublisherAppears)
{
  const TopicCase & topic_case = GetParam();
  const std::string topic = "/test_late_publisher/" + topic_case.name;

  std::unique_ptr<mapviz::MapvizPlugin> plugin = topic_case.create();
  plugin->SetNode(*g_node);

  // Mapviz is often started before the rest of the system.  The textured
  // marker display used to give up on a topic nothing published yet.
  LoadTopic(*plugin, topic_case.key, topic);
  EXPECT_TRUE(HasNoSubscribers(topic));

  auto pub = topic_case.advertise(topic);
  EXPECT_TRUE(HasSubscribers(topic));
}

TEST_P(LatePublisher, FindsATopicByItsRelativeName)
{
  const TopicCase & topic_case = GetParam();
  const std::string topic = "test_relative_topic/" + topic_case.name;
  auto pub = topic_case.advertise("/" + topic);

  std::unique_ptr<mapviz::MapvizPlugin> plugin = topic_case.create();
  plugin->SetNode(*g_node);

  // ROS lists only full names, so this used to wait forever.
  LoadTopic(*plugin, topic_case.key, topic);
  EXPECT_TRUE(HasSubscribers("/" + topic));
}

/// Every plugin that picks its message type from the topic's publishers, once
/// for each type it accepts.
INSTANTIATE_TEST_SUITE_P(
  Plugins, LatePublisher,
  ::testing::Values(
    AdvertisedCase<mapviz_plugins::AttitudeIndicatorPlugin, sensor_msgs::msg::Imu>(
      "attitude_indicator"),
    AdvertisedCase<mapviz_plugins::FloatPlugin, std_msgs::msg::Float64>("float"),
    AdvertisedCase<mapviz_plugins::GpsPlugin, gps_msgs::msg::GPSFix>("gps"),
    AdvertisedCase<mapviz_plugins::MarkerPlugin, visualization_msgs::msg::Marker>("marker"),
    AdvertisedCase<mapviz_plugins::MarkerPlugin, visualization_msgs::msg::MarkerArray>(
      "marker_array"),
    AdvertisedCase<mapviz_plugins::StringPlugin, std_msgs::msg::String>("string"),
    AdvertisedCase<
      mapviz_plugins::TexturedMarkerPlugin,
      marti_visualization_msgs::msg::TexturedMarker>("textured_marker"),
    AdvertisedCase<
      mapviz_plugins::TexturedMarkerPlugin,
      marti_visualization_msgs::msg::TexturedMarkerArray>("textured_marker_array")),
  [](const ::testing::TestParamInfo<TopicCase> & info) {return info.param.name;});

#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
INSTANTIATE_TEST_SUITE_P(
  GnssPlugin, LatePublisher,
  ::testing::Values(
    AdvertisedCase<mapviz_plugins::GpsPlugin, gps_msgs::msg::GNSSFix>("gnss")),
  [](const ::testing::TestParamInfo<TopicCase> & info) {return info.param.name;});
#endif

template<typename PluginT>
class InvalidTopicName : public ::testing::Test {};

using TypeWatchingPlugins = ::testing::Types<
  mapviz_plugins::AttitudeIndicatorPlugin, mapviz_plugins::FloatPlugin,
  mapviz_plugins::GpsPlugin, mapviz_plugins::StringPlugin,
  mapviz_plugins::TexturedMarkerPlugin>;
TYPED_TEST_SUITE(InvalidTopicName, TypeWatchingPlugins);

TYPED_TEST(InvalidTopicName, IsReported)
{
  TypeParam plugin;
  plugin.SetNode(*g_node);
  LoadTopic(plugin, "topic", "/not a topic");

  // Nothing can ever publish it, so waiting for its type would hide the error.
  const auto * status = plugin.GetConfigWidget(nullptr)->template findChild<QLabel *>("status");
  ASSERT_NE(nullptr, status);
  EXPECT_TRUE(status->text().startsWith("Invalid topic")) << status->text().toStdString();
}

namespace
{
struct StampCase
{
  std::string name;
  std::function<std::unique_ptr<mapviz::MapvizPlugin>()> create;
  /// Advertises the topic, and returns a function that publishes a message
  /// on it with a stamp before the epoch.
  std::function<std::function<void()>(const std::string &)> advertise;
};

/// Gives a message something for its plugin to draw, where it needs more
/// than a header.
template<typename MsgT>
void AddContent(MsgT &) {}

template<>
void AddContent(nav_msgs::msg::Path & path)
{
  // The path plugin reads the stamp for each pose.
  path.poses.resize(2);
  path.poses[1].pose.position.x = 1.0;
}

template<typename MsgT>
void PublishNegativeStamp(const typename rclcpp::Publisher<MsgT>::SharedPtr & pub)
{
  MsgT msg;
  msg.header.frame_id = "map";
  msg.header.stamp.sec = -1;
  AddContent(msg);
  pub->publish(msg);
}

/// A plugin with what Mapviz::Initialize() would give it, short of an
/// OpenGL context, so it handles the messages it receives.
template<typename PluginT>
class ReceivingPlugin : public PluginT
{
public:
  ReceivingPlugin()
  {
    this->tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
    this->canvas_ = &widget_;
    this->SetTargetFrame("map");
  }

private:
  QOpenGLWidget widget_;
};

template<typename PluginT, typename MsgT>
StampCase NegativeStampCase(const std::string & name)
{
  return {
    name,
    [] {return std::make_unique<ReceivingPlugin<PluginT>>();},
    [](const std::string & topic) -> std::function<void()> {
      typename rclcpp::Publisher<MsgT>::SharedPtr pub = g_node->create_publisher<MsgT>(topic, 10);
      return [pub]() {PublishNegativeStamp<MsgT>(pub);};
    }};
}

void PrintTo(const StampCase & stamp_case, std::ostream * os)
{
  *os << stamp_case.name;
}
}  // namespace

class NegativeStamp : public ::testing::TestWithParam<StampCase> {};

TEST_P(NegativeStamp, IsHandledWithoutAnException)
{
  const StampCase & stamp_case = GetParam();
  const std::string topic = "/test_negative_stamp/" + stamp_case.name;
  std::unique_ptr<mapviz::MapvizPlugin> plugin = stamp_case.create();
  plugin->SetNode(*g_node);
  // Advertise first: the marker plugins wait for a publisher to learn the type.
  const std::function<void()> publish = stamp_case.advertise(topic);
  LoadTopic(*plugin, "topic", topic);
  ASSERT_TRUE(HasSubscribers(topic));

  // Converting the stamp to rclcpp::Time threw.  In mapviz that dropped the
  // message partway through being handled, or ended mapviz.
  publish();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(g_node);
  EXPECT_NO_THROW(
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      QCoreApplication::processEvents();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });
  executor.remove_node(g_node);
}

INSTANTIATE_TEST_SUITE_P(
  Plugins, NegativeStamp,
  ::testing::Values(
    NegativeStampCase<mapviz_plugins::MarkerPlugin, visualization_msgs::msg::Marker>("marker"),
    NegativeStampCase<mapviz_plugins::OdometryPlugin, nav_msgs::msg::Odometry>("odometry"),
    NegativeStampCase<mapviz_plugins::PathPlugin, nav_msgs::msg::Path>("path"),
    NegativeStampCase<mapviz_plugins::PosePlugin, geometry_msgs::msg::PoseStamped>("pose"),
    NegativeStampCase<
      mapviz_plugins::TexturedMarkerPlugin,
      marti_visualization_msgs::msg::TexturedMarker>("textured_marker")),
  [](const ::testing::TestParamInfo<StampCase> & info) {return info.param.name;});

/// Records what a plugin reports through PrintError(), and exposes the
/// protected publishing slots of the plugins that have them.
template<typename PluginT>
class ErrorCapture : public PluginT
{
public:
  void PrintError(const std::string & message) override
  {
    errors.push_back(message);
    PluginT::PrintError(message);
  }

  std::vector<std::string> errors;
};

class PublishingDrawMarker : public ErrorCapture<mapviz_plugins::DrawMarkerPlugin>
{
public:
  using DrawMarkerPlugin::PublishMarker;
};

class PublishingDrawPolygon : public ErrorCapture<mapviz_plugins::DrawPolygonPlugin>
{
public:
  using DrawPolygonPlugin::PublishPolygon;
};

::testing::AssertionResult ReportedInvalid(
  const std::vector<std::string> & errors, const std::string & kind)
{
  for (const std::string & error : errors) {
    if (error.rfind("Invalid " + kind, 0) == 0) {
      return ::testing::AssertionSuccess();
    }
  }
  ::testing::AssertionResult result = ::testing::AssertionFailure();
  result << "no \"Invalid " << kind << "\" error among " << errors.size() << ":";
  for (const std::string & error : errors) {
    result << " [" << error << "]";
  }
  return result;
}

TEST(InvalidNames, ReportsARejectedSubscriptionTopic)
{
  ErrorCapture<mapviz_plugins::PosePlugin> plugin;
  plugin.SetNode(*g_node);

  EXPECT_NO_THROW(LoadTopic(plugin, "topic", "/test_invalid_names/not a topic"));

  EXPECT_TRUE(ReportedInvalid(plugin.errors, "topic name"));
}

TEST(InvalidNames, ReportsARejectedPublisherTopic)
{
  ErrorCapture<mapviz_plugins::PointClickPublisherPlugin> plugin;
  plugin.SetNode(*g_node);

  EXPECT_NO_THROW(LoadTopic(plugin, "topic", "/test_invalid_names/not a topic"));

  EXPECT_TRUE(ReportedInvalid(plugin.errors, "topic name"));
}

TEST(InvalidNames, DrawMarkerDoesNotPublishToARejectedTopic)
{
  PublishingDrawMarker plugin;
  plugin.SetNode(*g_node);

  // Empty topics are rejected too, and used to throw here as well.
  for (const std::string topic : {"/test_invalid_names/not a topic", ""}) {
    SCOPED_TRACE("topic '" + topic + "'");
    plugin.errors.clear();
    LoadTopic(plugin, "topic", topic);
    EXPECT_NO_THROW(plugin.PublishMarker());
    EXPECT_TRUE(ReportedInvalid(plugin.errors, "topic name"));
  }
}

TEST(InvalidNames, DrawPolygonDoesNotPublishToARejectedTopic)
{
  PublishingDrawPolygon plugin;
  plugin.SetNode(*g_node);

  for (const std::string topic : {"/test_invalid_names/not a topic", ""}) {
    SCOPED_TRACE("topic '" + topic + "'");
    plugin.errors.clear();
    LoadTopic(plugin, "polygon_topic", topic);
    EXPECT_NO_THROW(plugin.PublishPolygon());
    EXPECT_TRUE(ReportedInvalid(plugin.errors, "topic name"));
  }
}

TEST(DrawMarkerConfig, KeepsTheVerticesThatCanBeRead)
{
  mapviz_plugins::DrawMarkerPlugin plugin;
  plugin.SetNode(*g_node);

  EXPECT_THROW(
    plugin.LoadConfigPlugin(
      YAML::Load("vertices: [[1, 2], [3, north], 4, [5, 6]]\nscale: 2.5\n"), ""),
    mapviz::UnreadableSettings);

  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;
  const YAML::Node saved = YAML::Load(emitter.c_str());
  EXPECT_DOUBLE_EQ(2.5, saved["scale"].as<double>());
  ASSERT_EQ(2u, saved["vertices"].size());
  EXPECT_DOUBLE_EQ(2.0, saved["vertices"][0][1].as<double>());
  EXPECT_DOUBLE_EQ(5.0, saved["vertices"][1][0].as<double>());

  // Like any other setting that can't be read, it leaves the current value.
  EXPECT_THROW(
    plugin.LoadConfigPlugin(YAML::Load("vertices: none\n"), ""), mapviz::UnreadableSettings);
  YAML::Emitter emitter_again;
  emitter_again << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter_again, "");
  emitter_again << YAML::EndMap;
  EXPECT_EQ(2u, YAML::Load(emitter_again.c_str())["vertices"].size());
}

/// A display that records its last warning, which its status then shows.
template<typename PluginT>
class WarningCapture : public PluginT
{
public:
  std::string warning;

protected:
  void PrintWarning(const std::string & message) override
  {
    warning = message;
    PluginT::PrintWarning(message);
  }
};

template<typename PluginT>
void ExpectTopicFollowedWhileHidden(const std::string & prefix)
{
  WarningCapture<PluginT> plugin;
  plugin.SetNode(*g_node);
  LoadTopic(plugin, "topic", prefix + "/first");
  ASSERT_TRUE(HasSubscribers(prefix + "/first"));

  plugin.SetVisible(false);
  LoadTopic(plugin, "topic", prefix + "/second");
  EXPECT_TRUE(HasNoSubscribers(prefix + "/first"));
  EXPECT_TRUE(HasNoSubscribers(prefix + "/second"));
  plugin.SetVisible(true);
  EXPECT_TRUE(HasSubscribers(prefix + "/second"));
  EXPECT_EQ("No messages received", plugin.warning);

  // Disparity kept the old topic when it was cleared, and subscribed to it
  // again when it was shown (#1222).
  plugin.SetVisible(false);
  EXPECT_TRUE(HasNoSubscribers(prefix + "/second"));
  LoadTopic(plugin, "topic", "");
  plugin.SetVisible(true);
  // Give a wrong subscription time to show up.
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(0u, g_node->count_subscribers(prefix + "/second"));
  EXPECT_EQ("No messages received", plugin.warning);
}

TEST(HiddenDisplay, ImageFollowsItsTopic)
{
  ExpectTopicFollowedWhileHidden<mapviz_plugins::ImagePlugin>("/test_hidden/image");
}

TEST(HiddenDisplay, DisparityFollowsItsTopic)
{
  ExpectTopicFollowedWhileHidden<mapviz_plugins::DisparityPlugin>("/test_hidden/disparity");
}

TEST(ImageTransport, SubscribesAgainWhenShown)
{
  // Only a display with the default transport did (#1222).
  for (const std::string transport : {"default", "raw"}) {
    SCOPED_TRACE(transport);
    const std::string topic = "/test_image_transport/hidden_" + transport;
    mapviz_plugins::ImagePlugin plugin;
    plugin.SetNode(*g_node);
    plugin.LoadConfigPlugin(
      YAML::Load("topic: " + topic + "\nimage_transport: " + transport + "\n"), "");
    ASSERT_TRUE(HasSubscribers(topic));

    for (int i = 0; i < 2; i++) {
      plugin.SetVisible(false);
      EXPECT_TRUE(HasNoSubscribers(topic));
      plugin.SetVisible(true);
      EXPECT_TRUE(HasSubscribers(topic));
      EXPECT_EQ(1u, g_node->count_subscribers(topic));
    }
  }
}

TEST(ImageTransport, ReportsATransportThatIsNotInstalled)
{
  // A config saved where a transport plugin was installed can name one that
  // isn't installed here.
  ErrorCapture<mapviz_plugins::ImagePlugin> plugin;
  plugin.SetNode(*g_node);

  EXPECT_NO_THROW(
    plugin.LoadConfigPlugin(
      YAML::Load(
        "topic: /test_image_transport/camera\n"
        "image_transport: not_installed\n"),
      ""));

  ASSERT_FALSE(plugin.errors.empty());
  EXPECT_EQ(plugin.errors.back(), "Image transport \"not_installed\" is not available");
}

TEST(RouteTopics, SubscribesToThePositionTopicWithoutARouteTopic)
{
  mapviz_plugins::RoutePlugin plugin;
  plugin.SetNode(*g_node);

  // The position subscription used to be created on the route topic, which
  // is empty here, so the whole load failed with "topic name must not be
  // empty string" (#913).
  EXPECT_NO_THROW(
    plugin.LoadConfigPlugin(
      YAML::Load(
        "topic: ''\n"
        "postopic: /test_route_topics/position\n"),
      ""));

  EXPECT_TRUE(HasSubscribers("/test_route_topics/position"));
}

TEST(RouteTopics, KeepsRouteAndPositionSubscriptionsApart)
{
  mapviz_plugins::RoutePlugin plugin;
  plugin.SetNode(*g_node);

  plugin.LoadConfigPlugin(
    YAML::Load(
      "topic: /test_route_topics/apart/route\n"
      "postopic: /test_route_topics/apart/position\n"),
    "");

  // One subscription each; a mix-up puts both on the same topic.
  EXPECT_TRUE(HasSubscribers("/test_route_topics/apart/route"));
  EXPECT_TRUE(HasSubscribers("/test_route_topics/apart/position"));
  EXPECT_EQ(1u, g_node->count_subscribers("/test_route_topics/apart/route"));
  EXPECT_EQ(1u, g_node->count_subscribers("/test_route_topics/apart/position"));
}

TEST(OccupancyGridTopics, SubscribesToUpdatesOnlyWhenChecked)
{
  const std::string grid = "/test_occupancy_grid_topics/map";
  const std::string updates = grid + "_updates";

  mapviz_plugins::OccupancyGridPlugin plugin;
  plugin.SetNode(*g_node);

  // Updates arrive on "<topic>_updates", never on the grid topic itself
  // (#918).
  plugin.LoadConfigPlugin(YAML::Load("topic: " + grid + "\nupdate: true\n"), "");
  EXPECT_TRUE(HasSubscribers(grid));
  EXPECT_TRUE(HasSubscribers(updates));
  EXPECT_EQ(1u, g_node->count_subscribers(grid));

  // Unchecking used to resubscribe instead of unsubscribing (#918).
  plugin.LoadConfigPlugin(YAML::Load("update: false\n"), "");
  EXPECT_TRUE(HasNoSubscribers(updates));
  EXPECT_TRUE(HasSubscribers(grid));

  plugin.LoadConfigPlugin(YAML::Load("update: true\n"), "");
  EXPECT_TRUE(HasSubscribers(updates));
}

TEST(OccupancyGridTopics, UpdatesUseTheDisplaysQos)
{
  const std::string grid = "/test_occupancy_grid_topics/qos_map";
  const std::string updates = grid + "_updates";

  mapviz_plugins::OccupancyGridPlugin plugin;
  plugin.SetNode(*g_node);

  plugin.LoadConfigPlugin(
    YAML::Load(
      "topic: " + grid + "\nupdate: false\n"
      "qos_reliability: " + std::to_string(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT) + "\n"),
    "");
  EXPECT_TRUE(SubscribedWith(grid, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT));

  // Checking the box used to subscribe to updates with the default QoS
  // (#1018).
  plugin.LoadConfigPlugin(YAML::Load("update: true\n"), "");
  EXPECT_TRUE(SubscribedWith(updates, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT));
}

TEST(OccupancyGridTopics, SubscribesToATypedTopicOnceItIsFinished)
{
  const std::string first = "/test_occupancy_grid_topics/typed_map";
  const std::string partial = "/test_occupancy_grid_topics/atyped_map";
  const std::string second = "/test_occupancy_grid_topics/abtyped_map";

  mapviz_plugins::OccupancyGridPlugin plugin;
  plugin.SetNode(*g_node);
  LoadTopic(plugin, "topic", first);
  EXPECT_TRUE(HasSubscribers(first));

  auto * field = plugin.GetConfigWidget(nullptr)->findChild<QLineEdit *>(QString("topic_grid"));
  ASSERT_NE(nullptr, field);
  const auto press = [field](Qt::Key key, const QString & text) {
      QKeyEvent event(QEvent::KeyPress, key, Qt::NoModifier, text);
      QCoreApplication::sendEvent(field, &event);
    };

  // Each letter used to subscribe to the name so far, and to move the cursor
  // to the end, so the next letter landed there (#1261).
  field->setCursorPosition(static_cast<int>(first.find("typed")));
  press(Qt::Key_A, "a");
  EXPECT_EQ(partial, field->text().toStdString());

  // Turning on updates before the name is finished doesn't subscribe to it
  // either.
  auto * updates =
    plugin.GetConfigWidget(nullptr)->findChild<QCheckBox *>(QString("checkbox_update"));
  ASSERT_NE(nullptr, updates);
  updates->setChecked(true);
  EXPECT_TRUE(HasSubscribers(first + "_updates"));
  EXPECT_TRUE(HasNoSubscribers(partial + "_updates"));

  press(Qt::Key_B, "b");
  EXPECT_EQ(second, field->text().toStdString());
  EXPECT_TRUE(HasSubscribers(first));
  EXPECT_TRUE(HasNoSubscribers(partial));
  EXPECT_TRUE(HasNoSubscribers(second));

  press(Qt::Key_Return, "\r");
  EXPECT_TRUE(HasSubscribers(second));
  EXPECT_TRUE(HasSubscribers(second + "_updates"));
  EXPECT_TRUE(HasNoSubscribers(first));
  EXPECT_TRUE(HasNoSubscribers(first + "_updates"));
}

TEST(OccupancyGridTopics, DoesNotSubscribeToUpdatesWithoutAGridTopic)
{
  mapviz_plugins::OccupancyGridPlugin plugin;
  plugin.SetNode(*g_node);

  // Checking the box with no topic must not subscribe to a bare "_updates".
  EXPECT_NO_THROW(plugin.LoadConfigPlugin(YAML::Load("topic: ''\nupdate: true\n"), ""));
  EXPECT_TRUE(HasNoSubscribers("/_updates"));
}

namespace mapviz_plugins
{
class MeasuringPluginTest : public ::testing::Test
{
protected:
  /// Places vertices as if they had been clicked, then measures.
  static void Measure(MeasuringPlugin & plugin, const std::vector<tf2::Vector3> & vertices)
  {
    plugin.vertices_.clear();
    for (const tf2::Vector3 & vertex : vertices) {
      plugin.vertices_.push_back({plugin.target_frame_, vertex});
    }
    plugin.UpdateMeasurements();
  }

  static const std::vector<double> & Measurements(const MeasuringPlugin & plugin)
  {
    return plugin.measurements_;
  }

  static std::string TotalText(const MeasuringPlugin & plugin)
  {
    return plugin.ui_.totaldistance->text().toStdString();
  }

  static std::string LastSegmentText(const MeasuringPlugin & plugin)
  {
    return plugin.ui_.measurement->text().toStdString();
  }
};
}  // namespace mapviz_plugins

using mapviz_plugins::MeasuringPluginTest;

TEST_F(MeasuringPluginTest, CountsAPointAtTheOrigin)
{
  mapviz_plugins::MeasuringPlugin plugin;
  plugin.SetNode(*g_node);

  // The origin used to double as "no previous point", so a click at (0, 0)
  // was left out of the distance (#924).
  Measure(plugin, {tf2::Vector3(0, 0, 0), tf2::Vector3(3, 4, 0)});

  ASSERT_EQ(2u, Measurements(plugin).size());
  EXPECT_DOUBLE_EQ(5.0, Measurements(plugin)[0]);
  EXPECT_DOUBLE_EQ(5.0, Measurements(plugin).back());
  EXPECT_EQ("5.000 meters", TotalText(plugin));
  EXPECT_EQ("5.000 meters", LastSegmentText(plugin));
}

TEST_F(MeasuringPluginTest, CountsTheOriginInTheMiddleOfAPath)
{
  mapviz_plugins::MeasuringPlugin plugin;
  plugin.SetNode(*g_node);

  Measure(
    plugin,
    {tf2::Vector3(3, 4, 0), tf2::Vector3(0, 0, 0), tf2::Vector3(0, 2, 0)});

  // One measurement per segment, then the total.
  ASSERT_EQ(3u, Measurements(plugin).size());
  EXPECT_DOUBLE_EQ(5.0, Measurements(plugin)[0]);
  EXPECT_DOUBLE_EQ(2.0, Measurements(plugin)[1]);
  EXPECT_DOUBLE_EQ(7.0, Measurements(plugin)[2]);
  EXPECT_EQ("7.000 meters", TotalText(plugin));
  EXPECT_EQ("2.000 meters", LastSegmentText(plugin));
}

TEST_F(MeasuringPluginTest, ShowsLongDistancesInFull)
{
  // These were rounded to four digits, and shown as 1.235e+04 (#1235).
  mapviz_plugins::MeasuringPlugin plugin;
  plugin.SetNode(*g_node);

  Measure(
    plugin,
    {tf2::Vector3(0, 0, 0), tf2::Vector3(1234567, 0, 0), tf2::Vector3(1234567, 12345.678, 0)});

  EXPECT_EQ("12345.678 meters", LastSegmentText(plugin));
  EXPECT_EQ("1246912.678 meters", TotalText(plugin));
}

TEST_F(MeasuringPluginTest, ShowsNothingForASinglePoint)
{
  mapviz_plugins::MeasuringPlugin plugin;
  plugin.SetNode(*g_node);

  Measure(plugin, {tf2::Vector3(1, 1, 0)});

  ASSERT_EQ(1u, Measurements(plugin).size());
  EXPECT_DOUBLE_EQ(0.0, Measurements(plugin)[0]);
  EXPECT_EQ("", TotalText(plugin));
  EXPECT_EQ("", LastSegmentText(plugin));
}

/// Loads a marker display saved with @p saved_type while its topic is published
/// as PublishedT, and waits for the display to switch to the published type.
template<typename PublishedT>
void ExpectMarkerTypeCorrected(
  const std::string & topic, const std::string & saved_type, const std::string & published_type)
{
  // Fast DDS refuses two types on one topic within a participant, so the
  // publisher gets a context, and so a participant, of its own.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto publisher_node = std::make_shared<rclcpp::Node>(
    "test_marker_type_publisher", rclcpp::NodeOptions().context(context));

  mapviz_plugins::MarkerPlugin plugin;
  plugin.SetNode(*g_node);

  // Mapviz started before the publisher: the display subscribes with the saved
  // type, which puts that type in the topic list next to the published one.
  YAML::Node config;
  config["topic"] = topic;
  config["message_type"] = saved_type;
  plugin.LoadConfigPlugin(config, "");
  ASSERT_TRUE(HasSubscribers(topic));

  auto publisher = publisher_node->create_publisher<PublishedT>(topic, 10);

  // The display checks from a 1 s Qt timer.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (publisher->get_subscription_count() == 0 &&
    std::chrono::steady_clock::now() < deadline)
  {
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(1u, publisher->get_subscription_count());

  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;
  EXPECT_EQ(published_type, YAML::Load(emitter.c_str())["message_type"].as<std::string>(""));

  publisher.reset();
  publisher_node.reset();
  context->shutdown("test finished");
}

TEST(MarkerType, CorrectsASavedMarkerTypeToMarkerArray)
{
  ExpectMarkerTypeCorrected<visualization_msgs::msg::MarkerArray>(
    "/test_marker_type/saved_marker",
    "visualization_msgs/msg/Marker", "visualization_msgs/msg/MarkerArray");
}

TEST(MarkerType, CorrectsASavedMarkerArrayTypeToMarker)
{
  ExpectMarkerTypeCorrected<visualization_msgs::msg::Marker>(
    "/test_marker_type/saved_marker_array",
    "visualization_msgs/msg/MarkerArray", "visualization_msgs/msg/Marker");
}

namespace mapviz_plugins
{
/// Hands fixes to the GPS and NavSat plugins as their subscriptions do.
class FixFeeder
{
public:
  static void Receive(GpsPlugin & plugin, const gps_msgs::msg::GPSFix & fix)
  {
    plugin.handleGpsFix(std::make_shared<gps_msgs::msg::GPSFix>(fix));
  }

#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
  static void Receive(GpsPlugin & plugin, const gps_msgs::msg::GNSSFix & fix)
  {
    plugin.handleGnssFix(std::make_shared<gps_msgs::msg::GNSSFix>(fix));
  }
#endif

  static void Receive(NavSatPlugin & plugin, const sensor_msgs::msg::NavSatFix & fix)
  {
    plugin.handleNavSatFix(std::make_shared<sensor_msgs::msg::NavSatFix>(fix));
  }
};
}  // namespace mapviz_plugins

/// A GPS or NavSat plugin with the local XY origin already known, so it draws
/// the fixes it is given.
template<typename PluginT, typename FixT>
class FixFedPlugin : public PluginT
{
public:
  using Fix = FixT;

  FixFedPlugin()
  {
    this->SetNode(*g_node);
    this->tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
    *this->tf_manager_->LocalXyUtil() = swri_transform_util::LocalXyWgs84Util(29.45, -98.61);
  }

  void Receive(const FixT & fix) {mapviz_plugins::FixFeeder::Receive(*this, fix);}

  /// Forgets the local XY origin.
  void ForgetOrigin()
  {
    this->tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
  }

  void PrintError(const std::string & message) override {status = message;}
  void PrintWarning(const std::string & message) override {status = message;}

  /// The last error or warning shown.
  std::string status;

  size_t TrackPoints() const {return this->points().size();}
  tf2::Quaternion LastOrientation() const {return this->points().back().orientation;}
};

using FixFedGpsPlugin = FixFedPlugin<mapviz_plugins::GpsPlugin, gps_msgs::msg::GPSFix>;
using FixFedNavSatPlugin =
  FixFedPlugin<mapviz_plugins::NavSatPlugin, sensor_msgs::msg::NavSatFix>;

template<typename PluginT>
class FixTrack : public ::testing::Test {};

#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
using FixFedGnssPlugin = FixFedPlugin<mapviz_plugins::GpsPlugin, gps_msgs::msg::GNSSFix>;
using FixPlugins = ::testing::Types<FixFedGpsPlugin, FixFedGnssPlugin, FixFedNavSatPlugin>;
#else
using FixPlugins = ::testing::Types<FixFedGpsPlugin, FixFedNavSatPlugin>;
#endif
TYPED_TEST_SUITE(FixTrack, FixPlugins);

TYPED_TEST(FixTrack, KeepsGrowingAfterAFixWithoutAnAltitude)
{
  TypeParam plugin;
  typename TypeParam::Fix fix;
  fix.status.status = decltype(fix.status)::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;

  // A 2D fix, then 3D ones.
  fix.altitude = std::nan("");
  plugin.Receive(fix);
  fix.altitude = 250.0;
  for (int i = 0; i < 2; i++) {
    fix.latitude += 0.001;
    plugin.Receive(fix);
  }

  EXPECT_EQ(3u, plugin.TrackPoints());
}

TYPED_TEST(FixTrack, SaysWhyAFixIsNotDrawn)
{
  // The status stayed at "No messages received" (#1243).
  TypeParam plugin;
  typename TypeParam::Fix fix;
  fix.status.status = decltype(fix.status)::STATUS_FIX;
  fix.latitude = std::nan("");
  fix.longitude = std::nan("");
  plugin.Receive(fix);
  EXPECT_EQ("The last fix has no position", plugin.status);

  fix.latitude = 29.45;
  fix.longitude = -98.61;
  plugin.status.clear();
  plugin.Receive(fix);
  EXPECT_EQ("", plugin.status);
  EXPECT_EQ(1u, plugin.TrackPoints());

  plugin.ForgetOrigin();
  plugin.Receive(fix);
  EXPECT_EQ("No origin initialized; dropping messages", plugin.status);
  EXPECT_EQ(1u, plugin.TrackPoints());
}

TYPED_TEST(FixTrack, KeepsAFixWithANegativeStamp)
{
  TypeParam plugin;
  typename TypeParam::Fix fix;
  fix.header.stamp.sec = -1;
  fix.status.status = decltype(fix.status)::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;
  fix.altitude = 250.0;

  EXPECT_NO_THROW(plugin.Receive(fix));
  EXPECT_EQ(1u, plugin.TrackPoints());
}

TEST(GpsTrack, GivesAFixWithoutATrackNoHeading)
{
  FixFedGpsPlugin plugin;
  gps_msgs::msg::GPSFix fix;
  fix.status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;
  fix.track = std::nan("");

  plugin.Receive(fix);

  ASSERT_EQ(1u, plugin.TrackPoints());
  const tf2::Quaternion orientation = plugin.LastOrientation();
  EXPECT_DOUBLE_EQ(1.0, orientation.w());
  EXPECT_DOUBLE_EQ(0.0, orientation.z());
}

/// Loads a GPS display before anything publishes its topic, and waits until it
/// receives a fix that is published as FixT.
template<typename FixT>
void ExpectGpsTopicReceived(const std::string & topic)
{
  // Fast DDS refuses two types on one topic within a participant, so the
  // publisher gets a context, and so a participant, of its own.
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);
  auto publisher_node = std::make_shared<rclcpp::Node>(
    "test_gps_topic_publisher", rclcpp::NodeOptions().context(context));

  FixFedPlugin<mapviz_plugins::GpsPlugin, FixT> plugin;
  YAML::Node config;
  config["topic"] = topic;
  plugin.LoadConfigPlugin(config, "");

  auto publisher = publisher_node->create_publisher<FixT>(topic, 10);
  FixT fix;
  fix.status.status = decltype(fix.status)::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(g_node);

  // The display looks for the type from a 1 s Qt timer.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (plugin.TrackPoints() == 0 && std::chrono::steady_clock::now() < deadline) {
    publisher->publish(fix);
    executor.spin_some();
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(1u, plugin.TrackPoints());

  publisher.reset();
  publisher_node.reset();
  context->shutdown("test finished");
}

TEST(GpsTopic, ReceivesGpsFixes)
{
  ExpectGpsTopicReceived<gps_msgs::msg::GPSFix>("/test_gps_topic/gps_fix");
}

TEST(GpsTrack, UsesTheTrackAsItsHeading)
{
  FixFedGpsPlugin plugin;
  gps_msgs::msg::GPSFix fix;
  fix.status.status = gps_msgs::msg::GPSStatus::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;
  fix.track = 30.0;
  plugin.Receive(fix);

  // 30 degrees clockwise from north is 60 degrees counter-clockwise from east.
  ASSERT_EQ(1u, plugin.TrackPoints());
  EXPECT_NEAR(std::sin(M_PI / 6.0), plugin.LastOrientation().z(), 1e-9);
  EXPECT_NEAR(std::cos(M_PI / 6.0), plugin.LastOrientation().w(), 1e-9);
}

#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
TEST(GpsTopic, ReceivesGnssFixes)
{
  ExpectGpsTopicReceived<gps_msgs::msg::GNSSFix>("/test_gps_topic/gnss_fix");
}

TEST(GnssTrack, UsesTheCourseAsItsHeading)
{
  FixFedGnssPlugin plugin;
  gps_msgs::msg::GNSSFix fix;
  fix.status.status = gps_msgs::msg::GNSSStatus::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;
  // Unlike the track of a GPSFix, this is in radians.
  fix.course_over_ground = M_PI / 6.0;
  plugin.Receive(fix);

  ASSERT_EQ(1u, plugin.TrackPoints());
  EXPECT_NEAR(std::sin(M_PI / 6.0), plugin.LastOrientation().z(), 1e-9);
  EXPECT_NEAR(std::cos(M_PI / 6.0), plugin.LastOrientation().w(), 1e-9);
}

TEST(GnssTrack, GivesAFixWithoutACourseNoHeading)
{
  FixFedGnssPlugin plugin;
  gps_msgs::msg::GNSSFix fix;
  fix.status.status = gps_msgs::msg::GNSSStatus::STATUS_FIX;
  fix.latitude = 29.45;
  fix.longitude = -98.61;
  fix.course_over_ground = std::nan("");
  plugin.Receive(fix);

  ASSERT_EQ(1u, plugin.TrackPoints());
  EXPECT_DOUBLE_EQ(1.0, plugin.LastOrientation().w());
  EXPECT_DOUBLE_EQ(0.0, plugin.LastOrientation().z());
}
#endif

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_plugin_config");
  g_canvas = std::make_unique<QOpenGLWidget>();

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_canvas.reset();
  g_node.reset();
  rclcpp::shutdown();
  return result;
}
