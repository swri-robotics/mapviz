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
#include <QChar>
#include <QColor>
#include <QImage>
#include <QLabel>
#include <QListWidget>
#include <QListWidgetItem>
#include <QOpenGLWidget>
#include <QPainter>
#include <QRgb>
#include <QString>
#include <QTransform>
#include <Qt>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <builtin_interfaces/msg/duration.hpp>
#include <mapviz_plugins/marker_lifetime.hpp>
#include <mapviz_plugins/marker_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include "ui_marker_config.h"  // NOLINT(build/include_subdir)

using visualization_msgs::msg::Marker;

namespace
{
rclcpp::Node::SharedPtr g_node;

size_t g_logged_lines = 0;
size_t g_logged_bytes = 0;

/// An rcutils log output handler that only counts what it is given.
void CountLog(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  va_list copy;
  va_copy(copy, *args);
  const int size = std::vsnprintf(nullptr, 0, format, copy);
  va_end(copy);
  g_logged_lines++;
  g_logged_bytes += size > 0 ? static_cast<size_t>(size) : 0;
}

/// A marker in the map frame, which is also the display's target frame, so
/// it needs no transform.
Marker MapMarker(int32_t type, const std::string & ns = "test")
{
  Marker marker;
  marker.header.frame_id = "map";
  marker.ns = ns;
  marker.id = 1;
  marker.type = type;
  marker.action = Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color.r = 1.0;
  marker.color.a = 1.0;
  return marker;
}

geometry_msgs::msg::Point Point(double x, double y)
{
  geometry_msgs::msg::Point point;
  point.x = x;
  point.y = y;
  return point;
}

std_msgs::msg::ColorRGBA Color(float r, float g, float b)
{
  std_msgs::msg::ColorRGBA color;
  color.r = r;
  color.g = g;
  color.b = b;
  color.a = 1.0f;
  return color;
}
}  // namespace

namespace mapviz_plugins
{
class MarkerPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Receiving a marker looks up its transform, which Mapviz normally makes
    // possible through Initialize().  That also needs an OpenGL context, so
    // hand over a transform manager and canvas directly.
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
    plugin_.canvas_ = &canvas_;
    plugin_.SetTargetFrame("map");
  }

  void Receive(const Marker & marker) {plugin_.processMarker(marker);}

  /// The points kept for drawing the marker, in the target frame.
  std::vector<tf2::Vector3> Points(const Marker & marker)
  {
    std::vector<tf2::Vector3> points;
    const auto & data = plugin_.markers_.at(std::make_pair(marker.ns, marker.id));
    EXPECT_TRUE(data.transformed);
    for (const auto & point : data.points) {
      points.push_back(point.transformed_point);
    }
    return points;
  }

  /// Where the arrow's tip is drawn, in the target frame.
  tf2::Vector3 ArrowTip(const Marker & marker)
  {
    return plugin_.markers_.at(std::make_pair(marker.ns, marker.id)).points.at(0)
           .transformed_arrow_point;
  }

  QColor PointColor(const Marker & marker, size_t i)
  {
    const auto & color = plugin_.markers_.at(std::make_pair(marker.ns, marker.id)).points[i].color;
    return QColor::fromRgbF(color.r, color.g, color.b, color.a);
  }

  static std::vector<tf2::Vector3> Outline(double yaw, double diameter_x, double diameter_y)
  {
    return MarkerPlugin::EllipseOutline(tf2::Vector3(5, 5, 0), yaw, diameter_x, diameter_y);
  }

  /// Leave the marker with no points, as processMarker() does when it
  /// throws while rebuilding them (on a negative stamp, for one).
  void ClearPoints(const Marker & marker)
  {
    plugin_.markers_.at(std::make_pair(marker.ns, marker.id)).points.clear();
  }

  void TransformMarkers() {plugin_.Transform();}

  void PrintError(const std::string & message) {plugin_.PrintError(message);}
  void PrintInfo(const std::string & message) {plugin_.PrintInfo(message);}
  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  void SetNamespaceVisible(const std::string & ns, bool visible)
  {
    plugin_.marker_visible_[ns] = visible;
  }

  QListWidget * NamespaceList() {return plugin_.ui_.nsList;}

  std::string Save()
  {
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin_.SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return emitter.c_str();
  }

  void Load(const std::string & config) {plugin_.LoadConfigPlugin(YAML::Load(config), "");}

  /// Uncheck the namespace list's first item and apply it, as Draw() does.
  void UncheckFirstNamespace()
  {
    plugin_.ui_.nsList->item(0)->setCheckState(Qt::Unchecked);
    plugin_.ReadNamespaceVisibility();
  }

  /// How many pixels Paint() colors in a blank 200 by 200 image, with the
  /// map's origin in the middle.
  int PaintedPixels()
  {
    QImage image(200, 200, QImage::Format_ARGB32);
    image.fill(Qt::transparent);
    {
      QPainter painter(&image);
      painter.setWorldTransform(QTransform::fromTranslate(100, 100));
      plugin_.Paint(&painter, 0, 0, 1);
    }
    int painted = 0;
    for (int y = 0; y < image.height(); y++) {
      for (int x = 0; x < image.width(); x++) {
        painted += qAlpha(image.pixel(x, y)) != 0;
      }
    }
    return painted;
  }

  QOpenGLWidget canvas_;
  MarkerPlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::MarkerPluginTest;

TEST_F(MarkerPluginTest, CubeListKeepsASquarePerCube)
{
  // The cube centers used to be kept as a single polygon (#1016).
  Marker marker = MapMarker(Marker::CUBE_LIST);
  marker.scale.x = 1.0;
  marker.scale.y = 2.0;
  marker.points = {Point(0, 0), Point(10, 0)};
  marker.colors = {Color(1, 0, 0), Color(0, 0, 1)};
  Receive(marker);

  const std::vector<tf2::Vector3> points = Points(marker);
  ASSERT_EQ(8u, points.size());
  const std::vector<tf2::Vector3> expected = {
    {0.5, 1, 0}, {-0.5, 1, 0}, {-0.5, -1, 0}, {0.5, -1, 0},
    {10.5, 1, 0}, {9.5, 1, 0}, {9.5, -1, 0}, {10.5, -1, 0}};
  for (size_t i = 0; i < expected.size(); i++) {
    SCOPED_TRACE("corner " + std::to_string(i));
    EXPECT_NEAR(expected[i].x(), points[i].x(), 1e-9);
    EXPECT_NEAR(expected[i].y(), points[i].y(), 1e-9);
  }

  // Each cube keeps its own color.
  EXPECT_EQ(QColor(Qt::red), PointColor(marker, 0));
  EXPECT_EQ(QColor(Qt::red), PointColor(marker, 3));
  EXPECT_EQ(QColor(Qt::blue), PointColor(marker, 4));
  EXPECT_EQ(QColor(Qt::blue), PointColor(marker, 7));
}

TEST_F(MarkerPluginTest, KeepsAMarkerWithANegativeStamp)
{
  // Converting the stamp threw after the arrow's points were cleared, which
  // left an arrow with no points to be drawn.
  Marker marker = MapMarker(Marker::ARROW);
  Receive(marker);
  marker.header.stamp.sec = -1;
  EXPECT_NO_THROW(Receive(marker));

  EXPECT_EQ(1u, Points(marker).size());
}

TEST_F(MarkerPluginTest, CubeListTurnsWithTheMarker)
{
  Marker marker = MapMarker(Marker::CUBE_LIST);
  marker.scale.x = 1.0;
  marker.scale.y = 2.0;
  // A quarter turn about z.
  marker.pose.orientation.z = std::sqrt(0.5);
  marker.pose.orientation.w = std::sqrt(0.5);
  marker.points = {Point(0, 0)};
  Receive(marker);

  const std::vector<tf2::Vector3> points = Points(marker);
  ASSERT_EQ(4u, points.size());
  EXPECT_NEAR(-1.0, points[0].x(), 1e-9);
  EXPECT_NEAR(0.5, points[0].y(), 1e-9);
}

TEST_F(MarkerPluginTest, SpheresAndCylindersUseTheScaleAsTheDiameter)
{
  // The scale used to be taken as the radius, drawing them twice as wide as
  // RViz does (#1016).
  const std::vector<tf2::Vector3> outline = Outline(0.0, 2.0, 4.0);
  ASSERT_FALSE(outline.empty());
  double max_x = 0.0;
  double max_y = 0.0;
  for (const tf2::Vector3 & point : outline) {
    max_x = std::max(max_x, std::abs(point.x() - 5));
    max_y = std::max(max_y, std::abs(point.y() - 5));
  }
  EXPECT_NEAR(1.0, max_x, 1e-9);
  EXPECT_NEAR(2.0, max_y, 1e-9);

  // The outline closes on itself.
  EXPECT_NEAR(outline.front().x(), outline.back().x(), 1e-9);
  EXPECT_NEAR(outline.front().y(), outline.back().y(), 1e-9);
}

TEST_F(MarkerPluginTest, EllipseTurnsWithTheMarker)
{
  double max_x = 0.0;
  for (const tf2::Vector3 & point : Outline(M_PI / 2, 2.0, 4.0)) {
    max_x = std::max(max_x, std::abs(point.x() - 5));
  }
  EXPECT_NEAR(2.0, max_x, 1e-9);
}

TEST_F(MarkerPluginTest, TextIsHiddenWithItsNamespace)
{
  Marker marker = MapMarker(Marker::TEXT_VIEW_FACING, "labels");
  marker.text = "Hello";
  Receive(marker);

  ASSERT_GT(PaintedPixels(), 0);

  // Unchecking the namespace used to leave its text on the map (#1016).
  SetNamespaceVisible("labels", false);
  EXPECT_EQ(0, PaintedPixels());

  SetNamespaceVisible("labels", true);
  EXPECT_GT(PaintedPixels(), 0);
}

TEST_F(MarkerPluginTest, ShortensALongNamespaceInTheList)
{
  // The list showed the whole namespace, and laying out a few namespaces
  // a megabyte long froze the GUI.
  Receive(MapMarker(Marker::CUBE, std::string(1 << 20, 'x')));

  ASSERT_EQ(1, NamespaceList()->count());
  const QString shown = NamespaceList()->item(0)->text();
  EXPECT_LE(shown.size(), 101);
  EXPECT_TRUE(shown.startsWith(QString(100, QChar('x'))));
  EXPECT_TRUE(shown.endsWith(QChar(0x2026)));

  Receive(MapMarker(Marker::CUBE, "short"));
  ASSERT_EQ(2, NamespaceList()->count());
  EXPECT_EQ(QString("short"), NamespaceList()->item(1)->text());
}

TEST_F(MarkerPluginTest, HidesALongNamespaceFromTheList)
{
  Marker marker = MapMarker(Marker::TEXT_VIEW_FACING, std::string(1 << 20, 'x'));
  marker.text = "Hello";
  Receive(marker);
  ASSERT_GT(PaintedPixels(), 0);

  UncheckFirstNamespace();
  EXPECT_EQ(0, PaintedPixels());
}

TEST_F(MarkerPluginTest, HidesANamespaceThatIsNotUtf8FromTheList)
{
  // The list's text was turned back into the namespace, which doesn't give
  // back bytes that aren't UTF-8, so such a namespace couldn't be hidden.
  Marker marker = MapMarker(Marker::TEXT_VIEW_FACING, "labels\xff");
  marker.text = "Hello";
  Receive(marker);
  ASSERT_GT(PaintedPixels(), 0);

  UncheckFirstNamespace();
  EXPECT_EQ(0, PaintedPixels());
}

TEST_F(MarkerPluginTest, KeepsANamespaceHiddenWhenItIsSavedAndLoaded)
{
  // Every namespace was shown again whenever mapviz started (#1379).
  Marker hidden = MapMarker(Marker::TEXT_VIEW_FACING, "a: #1");
  hidden.text = "Hello";
  Receive(hidden);
  Receive(MapMarker(Marker::CUBE, "shown"));
  UncheckFirstNamespace();
  const std::string saved = Save();

  Load("topic: /other");
  ASSERT_EQ(0, NamespaceList()->count());
  Load(saved);
  // Its markers can take a while to arrive, and mapviz can be closed before.
  EXPECT_EQ(saved, Save());

  Receive(MapMarker(Marker::CUBE, "shown"));
  Receive(hidden);
  ASSERT_EQ(2, NamespaceList()->count());
  EXPECT_EQ(Qt::Checked, NamespaceList()->item(0)->checkState());
  EXPECT_EQ(Qt::Unchecked, NamespaceList()->item(1)->checkState());
  EXPECT_EQ(0, PaintedPixels());
  EXPECT_EQ(saved, Save());

  // It can be shown again, and that is kept too.
  NamespaceList()->item(1)->setCheckState(Qt::Checked);
  EXPECT_TRUE(YAML::Load(Save())["hidden_namespaces"].IsSequence());
  EXPECT_EQ(0u, YAML::Load(Save())["hidden_namespaces"].size());
}

TEST_F(MarkerPluginTest, HidesNamespacesThatAreAlreadyShown)
{
  // As when a config is loaded into a display that is in use.
  Receive(MapMarker(Marker::CUBE, "a"));
  Receive(MapMarker(Marker::CUBE, "b"));
  UncheckFirstNamespace();
  Load("hidden_namespaces: [b]");
  EXPECT_EQ(Qt::Checked, NamespaceList()->item(0)->checkState());
  EXPECT_EQ(Qt::Unchecked, NamespaceList()->item(1)->checkState());
  // Other settings leave them alone.
  Load("use_pixel_scale: true");
  EXPECT_EQ(Qt::Unchecked, NamespaceList()->item(1)->checkState());
}

TEST_F(MarkerPluginTest, PlacesAnArrowByItsPose)
{
  // The pose was applied twice, so an arrow away from the origin was drawn in
  // the wrong place and at the wrong length (#1360).
  Marker marker = MapMarker(Marker::ARROW);
  marker.scale.x = 2.0;
  marker.pose.position.x = 10.0;
  marker.pose.position.y = 5.0;
  const auto expect_arrow = [&](double tip_x, double tip_y) {
      const tf2::Vector3 base = Points(marker).at(0);
      EXPECT_NEAR(10.0, base.x(), 1e-6);
      EXPECT_NEAR(5.0, base.y(), 1e-6);
      const tf2::Vector3 tip = ArrowTip(marker);
      EXPECT_NEAR(tip_x, tip.x(), 1e-6);
      EXPECT_NEAR(tip_y, tip.y(), 1e-6);
    };

  Receive(marker);
  expect_arrow(12.0, 5.0);

  // Facing +y.
  marker.pose.orientation.z = std::sqrt(0.5);
  marker.pose.orientation.w = std::sqrt(0.5);
  Receive(marker);
  expect_arrow(10.0, 7.0);

  // Each frame transforms it again.
  TransformMarkers();
  expect_arrow(10.0, 7.0);

  // Its points are relative to its pose, and give its length.
  marker.points = {Point(1, 0), Point(4, 0)};
  Receive(marker);
  EXPECT_NEAR(6.0, Points(marker).at(0).y(), 1e-6);
  EXPECT_NEAR(10.0, ArrowTip(marker).x(), 1e-6);
  EXPECT_NEAR(9.0, ArrowTip(marker).y(), 1e-6);
}

TEST_F(MarkerPluginTest, SkipsAnArrowWithoutPoints)
{
  // Transforming an arrow read its first point even when it had none, which
  // crashed mapviz.
  Marker marker = MapMarker(Marker::ARROW);
  Receive(marker);
  ClearPoints(marker);

  TransformMarkers();
  EXPECT_TRUE(Points(marker).empty());
}

TEST_F(MarkerPluginTest, SkipsTextWithoutPoints)
{
  Marker marker = MapMarker(Marker::TEXT_VIEW_FACING);
  marker.text = "label";
  Receive(marker);
  ASSERT_GT(PaintedPixels(), 0);
  ClearPoints(marker);

  TransformMarkers();
  EXPECT_EQ(0, PaintedPixels());
}

TEST_F(MarkerPluginTest, DrawsAnArrowAgainOnceItHasPoints)
{
  Marker marker = MapMarker(Marker::ARROW);
  marker.scale.x = 20.0;
  Receive(marker);
  ClearPoints(marker);
  TransformMarkers();

  Receive(marker);
  TransformMarkers();
  EXPECT_EQ(1u, Points(marker).size());
}

TEST_F(MarkerPluginTest, ReportsATransformThatIsLost)
{
  // Only a marker's arrival reported it (#1243).
  Receive(MapMarker(Marker::CUBE));
  TransformMarkers();
  EXPECT_EQ("OK", Status());
  plugin_.SetTargetFrame("nowhere");
  TransformMarkers();
  EXPECT_EQ("No transform between map and nowhere", Status());
  plugin_.SetTargetFrame("map");
  TransformMarkers();
  EXPECT_EQ("OK", Status());
}

TEST_F(MarkerPluginTest, ReportsOneMissingTransformOfTheMarkersShown)
{
  // Reporting them all would switch the status on every frame.
  Receive(MapMarker(Marker::CUBE, "a"));
  Marker marker = MapMarker(Marker::CUBE, "b");
  marker.header.frame_id = "first";
  Receive(marker);
  marker = MapMarker(Marker::CUBE, "c");
  marker.header.frame_id = "second";
  Receive(marker);
  TransformMarkers();
  EXPECT_EQ("No transform between first and map", Status());

  SetNamespaceVisible("b", false);
  TransformMarkers();
  EXPECT_EQ("No transform between second and map", Status());
  SetNamespaceVisible("c", false);
  TransformMarkers();
  EXPECT_EQ("OK", Status());
}

TEST_F(MarkerPluginTest, LogsAStatusThatAlternatesEveryFrameSparingly)
{
  // One marker in a frame with a fuzzed ID of megabytes and another that
  // draws switched the status between an error quoting the frame and "OK"
  // every frame; each switch logged the whole message, 13 MB a second.
  const std::string frame(100000, 'x');
  g_logged_lines = 0;
  g_logged_bytes = 0;
  const rcutils_logging_output_handler_t previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(CountLog);
  for (int i = 0; i < 100; ++i) {
    PrintError("No transform between " + frame + " and map");
    PrintInfo("OK");
  }
  rcutils_logging_set_output_handler(previous);
  EXPECT_EQ(2u, g_logged_lines);
  EXPECT_LT(g_logged_bytes, 1000u);
  EXPECT_EQ("OK", Status());

  // Another message is still logged.
  rcutils_logging_set_output_handler(CountLog);
  PrintError("No transform between base_link and map");
  rcutils_logging_set_output_handler(previous);
  EXPECT_EQ(3u, g_logged_lines);
}

TEST_F(MarkerPluginTest, HandlesALifetimeFarFromZero)
{
  // Adding the lifetime to the time threw, which left a new marker with an
  // expiry time in another clock, so every frame after that threw as well.
  Marker marker = MapMarker(Marker::TEXT_VIEW_FACING);
  marker.text = "label";
  marker.lifetime.sec = std::numeric_limits<int32_t>::min();
  EXPECT_NO_THROW(Receive(marker));
  int painted = -1;
  EXPECT_NO_THROW(painted = PaintedPixels());
  EXPECT_EQ(0, painted);

  marker.lifetime.sec = std::numeric_limits<int32_t>::max();
  EXPECT_NO_THROW(Receive(marker));
  EXPECT_NO_THROW(painted = PaintedPixels());
  EXPECT_GT(painted, 0);
}

/// The time a marker without a lifetime expires: the latest rclcpp::Time.
/// Built by hand because Humble's Time::max() only gives system time.
rclcpp::Time Forever()
{
  return rclcpp::Time(rclcpp::Time::max().nanoseconds(), RCL_ROS_TIME);
}

TEST(MarkerExpireTime, CountsFromNowWithGrace)
{
  const rclcpp::Time now(1000, 0, RCL_ROS_TIME);
  builtin_interfaces::msg::Duration lifetime;
  lifetime.sec = 2;
  const rclcpp::Time expire = mapviz_plugins::MarkerExpireTime(now, lifetime);
  EXPECT_EQ(rclcpp::Time(1007, 0, RCL_ROS_TIME), expire);
  EXPECT_EQ(RCL_ROS_TIME, expire.get_clock_type());
}

TEST(MarkerExpireTime, KeepsAMarkerWithoutALifetime)
{
  const rclcpp::Time now(1000, 0, RCL_ROS_TIME);
  EXPECT_EQ(
    Forever(),
    mapviz_plugins::MarkerExpireTime(now, builtin_interfaces::msg::Duration()));
}

TEST(MarkerExpireTime, StaysInRange)
{
  const rclcpp::Time now(1000, 0, RCL_ROS_TIME);
  builtin_interfaces::msg::Duration lifetime;
  lifetime.sec = std::numeric_limits<int32_t>::min();
  lifetime.nanosec = 999999999;
  EXPECT_EQ(0, mapviz_plugins::MarkerExpireTime(now, lifetime).nanoseconds());

  lifetime.sec = std::numeric_limits<int32_t>::max();
  const rclcpp::Time late(std::numeric_limits<int32_t>::max(), 0, RCL_ROS_TIME);
  EXPECT_EQ(Forever(), mapviz_plugins::MarkerExpireTime(late, lifetime));
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_marker_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
