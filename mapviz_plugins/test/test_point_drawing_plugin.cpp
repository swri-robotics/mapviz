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
#include <QCheckBox>
#include <QColor>
#include <QImage>
#include <QPixmap>
#include <QString>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <mapviz/widgets.hpp>
#include <mapviz_plugins/odometry_plugin.hpp>
#include <mapviz_plugins/point_drawing_plugin.hpp>
#include <mapviz_plugins/pose_plugin.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer.hpp>
#include "yaml-cpp/yaml.h"
#include "ui_odometry_config.h"  // NOLINT(build/include_subdir)

namespace
{
/// The Pose display, with the lap collection it shares with the GPS, NavSat
/// and Odometry displays opened up.  Collecting laps needs no OpenGL; only
/// drawing them does.
class LapPlugin : public mapviz_plugins::PosePlugin
{
public:
  using mapviz_plugins::PointDrawingPlugin::BufferSizeChanged;
  using mapviz_plugins::PointDrawingPlugin::ClearPoints;
  using mapviz_plugins::PointDrawingPlugin::SetColor;
  using mapviz_plugins::PointDrawingPlugin::SetDrawStyle;
  using mapviz_plugins::PointDrawingPlugin::bufferSize;
  using mapviz_plugins::PointDrawingPlugin::laps;
  using mapviz_plugins::PointDrawingPlugin::points;

  void Receive(double x, double y)
  {
    StampedPoint point;
    point.point = tf2::Vector3(x, y, 0.0);
    pushPoint(point);
  }

  /// Receives a point and collects laps, as each draw does.
  void Visit(double x, double y)
  {
    Receive(x, y);
    CollectLaps();
  }

  /// Drives once around a loop that starts and ends at (@p start, @p start).
  /// A lap ends on coming back within 3 m of the start after being more than
  /// 25 m away.
  void DriveLap(double start = 0.0)
  {
    for (double d : {10.0, 30.0, 50.0, 30.0, 10.0, 0.0}) {
      Visit(start + d, start + d);
    }
  }

  /// Gives the plugin what it needs to look up transforms.
  void InitializeTransforms(const rclcpp::Node::SharedPtr & node)
  {
    SetNode(*node);
    tf_buf_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(node, tf_buf_);
    initialized_ = true;
  }

  /// How many points are given a place on the map when a frame is drawn.
  int CountPlacedPoints()
  {
    placed_ = 0;
    Transform();
    return placed_;
  }

  void TransformPoint(
    StampedPoint & point, const swri_transform_util::Transform & transform) override
  {
    placed_++;
    PosePlugin::TransformPoint(point, transform);
  }

  std::vector<size_t> LapSizes() const
  {
    std::vector<size_t> sizes;
    for (const auto & lap : laps()) {
      sizes.push_back(lap.size());
    }
    return sizes;
  }

private:
  int placed_ = 0;
};
}  // namespace

TEST(PointDrawingLaps, KeepsEveryPointOfEveryLap)
{
  LapPlugin plugin;
  plugin.Visit(0.0, 0.0);

  plugin.DriveLap();
  plugin.DriveLap();
  plugin.DriveLap();

  // The first lap has the 5 points before its end, and the later ones also
  // start with the point the one before ended on.  Each new lap used to take
  // a point off the first one instead of its own last point (#1015).
  EXPECT_EQ((std::vector<size_t>{5, 6, 6}), plugin.LapSizes());
  // The current lap starts where the last one ended.
  ASSERT_EQ(1u, plugin.points().size());
  EXPECT_EQ(tf2::Vector3(0.0, 0.0, 0.0), plugin.points().front().point);
}

TEST(PointDrawingLaps, ClearingStartsLapsOver)
{
  LapPlugin plugin;
  plugin.BufferSizeChanged(50);
  plugin.Visit(0.0, 0.0);
  plugin.DriveLap();
  plugin.DriveLap();
  ASSERT_EQ(2u, plugin.laps().size());

  // Clearing the points used to leave the laps behind (#1015).
  plugin.ClearPoints();
  EXPECT_TRUE(plugin.laps().empty());
  EXPECT_TRUE(plugin.points().empty());
  EXPECT_EQ(50, plugin.bufferSize());

  // Collection starts over at the next point, keeping the buffer size.
  plugin.Visit(0.0, 0.0);
  plugin.DriveLap();
  EXPECT_EQ((std::vector<size_t>{5}), plugin.LapSizes());
  EXPECT_EQ(50, plugin.bufferSize());
}

TEST(PointDrawingLaps, FindsLapsWhenDrawnBetweenClearingAndTheNextPoint)
{
  // The lap then started at a position that was never received, and might
  // never be passed again (#1227).
  LapPlugin plugin;
  plugin.BufferSizeChanged(50);
  plugin.Visit(0.0, 0.0);
  plugin.ClearPoints();
  plugin.CollectLaps();
  EXPECT_EQ(50, plugin.bufferSize());

  plugin.Visit(1000.0, 1000.0);
  plugin.DriveLap(1000.0);
  EXPECT_EQ((std::vector<size_t>{5}), plugin.LapSizes());
  EXPECT_EQ(50, plugin.bufferSize());
}

TEST(PointDrawingLaps, FindsLapsWithABufferSizeOfOne)
{
  // No point is kept in the buffer before laps are collected.
  LapPlugin plugin;
  plugin.BufferSizeChanged(1);
  plugin.Visit(0.0, 0.0);
  plugin.DriveLap();
  EXPECT_EQ((std::vector<size_t>{5}), plugin.LapSizes());
}

TEST(PointDrawing, DrawsNoPointAfterClearing)
{
  // The last point is drawn along with the buffered ones.  Its frame is blank
  // after a clear, which matches the fixed frame while that isn't set.
  LapPlugin plugin;
  plugin.InitializeTransforms(std::make_shared<rclcpp::Node>("test_point_drawing_plugin"));
  plugin.SetTargetFrame("");
  EXPECT_EQ(0, plugin.CountPlacedPoints());

  plugin.Receive(1.0, 2.0);
  // Once in the buffer, and once as the last point.
  EXPECT_EQ(2, plugin.CountPlacedPoints());

  plugin.ClearPoints();
  EXPECT_EQ(0, plugin.CountPlacedPoints());
}

TEST(PointDrawing, DropsTheOldestPointsWhenTheBufferShrinks)
{
  LapPlugin plugin;
  for (int i = 0; i < 10; i++) {
    plugin.Receive(i, 0.0);
  }
  EXPECT_EQ(10u, plugin.points().size());

  plugin.BufferSizeChanged(5);
  ASSERT_FALSE(plugin.points().empty());
  EXPECT_LE(plugin.points().size(), 5u);
  EXPECT_EQ(tf2::Vector3(9.0, 0.0, 0.0), plugin.points().back().point);

  // Zero keeps them all.
  plugin.BufferSizeChanged(0);
  const size_t kept = plugin.points().size();
  for (int i = 10; i < 20; i++) {
    plugin.Receive(i, 0.0);
  }
  EXPECT_EQ(kept + 10, plugin.points().size());
}

TEST(PointDrawing, TheIconShowsTheStyleAndColor)
{
  LapPlugin plugin;
  mapviz::IconWidget icon;
  icon.resize(mapviz::IconWidget::IconSize(), mapviz::IconWidget::IconSize());
  plugin.SetIcon(&icon);
  const QColor color(10, 200, 30);
  plugin.SetColor(color);

  std::vector<QImage> images;
  for (const char * style : {"lines", "points", "arrows"}) {
    SCOPED_TRACE(style);
    plugin.SetDrawStyle(QString(style));
    const QImage image = icon.grab().toImage();
    int pixels = 0;
    for (int y = 0; y < image.height(); y++) {
      for (int x = 0; x < image.width(); x++) {
        pixels += image.pixelColor(x, y) == color ? 1 : 0;
      }
    }
    EXPECT_GT(pixels, 5);
    for (const QImage & other : images) {
      EXPECT_NE(other, image);
    }
    images.push_back(image);
  }
}

TEST(PointDrawingLaps, LapColorsStayValid)
{
  // Each lap turns the hue by 10 * pi degrees.  Hues past 359 used to be
  // passed to QColor::setHsv(), which makes an invalid color (#1015).
  for (int base_hue : {0, 200, 350, 359}) {
    const QColor base = QColor::fromHsv(base_hue, 200, 220);
    for (int lap = 0; lap <= 100; lap++) {
      const QColor color = mapviz_plugins::PointDrawingPlugin::LapColor(base, lap);
      ASSERT_TRUE(color.isValid()) << "hue " << base_hue << ", lap " << lap;
      EXPECT_GE(color.hue(), 0);
      EXPECT_LE(color.hue(), 359);
      EXPECT_EQ(200, color.saturation());
      EXPECT_EQ(220, color.value());
    }
  }

  // 350 + 10 * pi is 381.4, which wraps to 21.
  const QColor wrapped =
    mapviz_plugins::PointDrawingPlugin::LapColor(QColor::fromHsv(350, 200, 220), 1);
  EXPECT_EQ(21, wrapped.hue());
  // Gray has no hue (Qt reports -1); its laps stay gray.
  const QColor gray = mapviz_plugins::PointDrawingPlugin::LapColor(QColor(128, 128, 128), 3);
  EXPECT_TRUE(gray.isValid());
  EXPECT_EQ(0, gray.saturation());
}

namespace mapviz_plugins
{
class OdometryPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto node = std::make_shared<rclcpp::Node>("test_odometry_plugin");
    plugin_.SetNode(*node);
    plugin_.tf_buf_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    plugin_.tf_manager_ =
      std::make_shared<swri_transform_util::TransformManager>(node, plugin_.tf_buf_);
    plugin_.SetTargetFrame("map");
  }

  /// The first three rows and columns of a pose's covariance.
  using Covariance = std::array<double, 9>;

  void Receive(double x, double y, const Covariance & covariance)
  {
    auto odometry = std::make_shared<nav_msgs::msg::Odometry>();
    odometry->header.frame_id = "map";
    odometry->pose.pose.position.x = x;
    odometry->pose.pose.position.y = y;
    odometry->pose.pose.position.z = 7.0;
    for (size_t row = 0; row < 3; row++) {
      for (size_t col = 0; col < 3; col++) {
        odometry->pose.covariance[6 * row + col] = covariance[3 * row + col];
      }
    }
    plugin_.handleOdometry(odometry);
  }

  void ShowCovariance(bool show) {plugin_.ui_.show_covariance->setChecked(show);}

  /// The covariance outline of the @p i th buffered point, placed on the map as
  /// is done before each frame drawn.
  std::vector<tf2::Vector3> Outline(size_t i = 0)
  {
    plugin_.Transform();
    return plugin_.points().at(i).transformed_cov_points;
  }

  /// Checks that @p outline reaches @p dx and @p dy from (@p x, @p y).
  static void ExpectReach(
    const std::vector<tf2::Vector3> & outline, double x, double y, double dx, double dy)
  {
    ASSERT_FALSE(outline.empty());
    double reach_x = 0.0;
    double reach_y = 0.0;
    for (const tf2::Vector3 & point : outline) {
      reach_x = std::max(reach_x, std::abs(point.x() - x));
      reach_y = std::max(reach_y, std::abs(point.y() - y));
      EXPECT_DOUBLE_EQ(7.0, point.z());
    }
    EXPECT_NEAR(dx, reach_x, 1e-5);
    EXPECT_NEAR(dy, reach_y, 1e-5);
  }

  /// The timestamp interval saved after loading @p interval.
  std::string IntervalAfterLoading(const std::string & interval)
  {
    plugin_.LoadConfigPlugin(YAML::Load("show_timestamps: " + interval), "");
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin_.SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return YAML::Load(emitter.c_str())["show_timestamps"].as<std::string>();
  }

  OdometryPlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::OdometryPluginTest;

TEST_F(OdometryPluginTest, ShowsCovariancesOfPointsReceivedBeforeTheyWereTurnedOn)
{
  Receive(10.0, 20.0, {4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0});
  Receive(30.0, 20.0, {1.0, 0.0, 0.0, 0.0, 9.0, 0.0, 0.0, 0.0, 1.0});
  EXPECT_TRUE(Outline().empty());

  // Only messages that arrived later got an outline (#1264).
  ShowCovariance(true);
  ExpectReach(Outline(0), 10.0, 20.0, 6.0, 3.0);
  ExpectReach(Outline(1), 30.0, 20.0, 3.0, 9.0);

  ShowCovariance(false);
  Receive(50.0, 20.0, {4.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 1.0});
  ShowCovariance(true);
  ExpectReach(Outline(2), 50.0, 20.0, 6.0, 6.0);
}

TEST_F(OdometryPluginTest, OnlyUsesTheCovarianceOfXAndY)
{
  ShowCovariance(true);
  // A planar robot's z has no variance.  This was an error, and showed
  // nothing.
  Receive(0.0, 0.0, {4.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0});
  ExpectReach(Outline(0), 0.0, 0.0, 6.0, 3.0);

  // The outline seen from above is as wide as x varies, however that relates
  // to z.  It used to be the width at the z received, 3.6.
  Receive(100.0, 0.0, {4.0, 0.0, 1.6, 0.0, 1.0, 0.0, 1.6, 0.0, 1.0});
  ExpectReach(Outline(1), 100.0, 0.0, 6.0, 3.0);
}

TEST_F(OdometryPluginTest, ShowsNothingForAnInvalidCovariance)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  ShowCovariance(true);
  double x = 0.0;
  size_t i = 0;
  for (const Covariance & covariance : std::vector<Covariance>{
    {},
    {-1.0},
    {-1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0},
    {nan, nan, nan, nan, nan, nan, nan, nan, nan},
    {1.0, nan, 0.0, nan, 1.0, 0.0, 0.0, 0.0, 1.0},
    {1.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0},
    {1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e6},
    {inf, 0.0, 0.0, 0.0, inf, 0.0, 0.0, 0.0, inf}})
  {
    SCOPED_TRACE(i);
    Receive(x += 10.0, 0.0, covariance);
    EXPECT_TRUE(Outline(i++).empty());
  }
}

TEST_F(OdometryPluginTest, RoundsDownATimestampIntervalWithDecimals)
{
  // It is a number of points.  The widget took decimals, so configs may have
  // them, and 0.5 turned timestamps off (#1264).
  EXPECT_EQ("5", IntervalAfterLoading("5"));
  EXPECT_EQ("2", IntervalAfterLoading("2.75"));
  EXPECT_EQ("0", IntervalAfterLoading("0.5"));
  EXPECT_EQ("99", IntervalAfterLoading("1e30"));
  EXPECT_EQ("0", IntervalAfterLoading("-3"));
  EXPECT_EQ("0", IntervalAfterLoading(".nan"));
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
