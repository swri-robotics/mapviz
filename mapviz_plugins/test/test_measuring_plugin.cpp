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
#include <QColor>
#include <QEvent>
#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPixmap>
#include <QPointF>
#include <QString>
#include <Qt>

#include <cmath>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/widgets.hpp>
#include <mapviz_plugins/measuring_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer.hpp>
#include "yaml-cpp/yaml.h"
#include "ui_measuring_config.h"  // NOLINT(build/include_subdir)

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

namespace mapviz_plugins
{
class MeasuringPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Initialize() also needs an OpenGL context, so set up what it would.
    plugin_.tf_buf_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, plugin_.tf_buf_);
    plugin_.map_canvas_ = &canvas_;

    // In "map", "odom" is at (100, 50), turned to the left, and much higher.
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = "odom";
    transform.transform.translation.x = 100.0;
    transform.transform.translation.y = 50.0;
    transform.transform.translation.z = 200.0;
    transform.transform.rotation.z = std::sqrt(0.5);
    transform.transform.rotation.w = std::sqrt(0.5);
    plugin_.tf_buf_->setTransform(transform, "test", true);
  }

  /// Presses the left button at @p from and releases it at @p to.  The
  /// canvas's view hasn't been moved, so its coordinates are those of the fixed
  /// frame.  Within 15 of a point, this moves that point.
  void Drag(const QPointF & from, const QPointF & to)
  {
    Mouse(QEvent::MouseButtonPress, from, Qt::LeftButton);
    Mouse(QEvent::MouseMove, to, Qt::NoButton);
    Mouse(QEvent::MouseButtonRelease, to, Qt::LeftButton);
  }

  void Click(double x, double y) {Drag(QPointF(x, y), QPointF(x, y));}

  void RightClick(double x, double y)
  {
    Mouse(QEvent::MouseButtonPress, QPointF(x, y), Qt::RightButton);
    Mouse(QEvent::MouseButtonRelease, QPointF(x, y), Qt::RightButton);
  }

  /// Checks where the points are drawn, in the fixed frame.
  void ExpectPoints(const std::vector<QPointF> & expected) const
  {
    const std::vector<tf2::Vector3> & points = plugin_.transformed_vertices_;
    ASSERT_EQ(expected.size(), points.size());
    for (size_t i = 0; i < expected.size(); i++) {
      EXPECT_NEAR(expected[i].x(), points[i].x(), 1e-6) << "point " << i;
      EXPECT_NEAR(expected[i].y(), points[i].y(), 1e-6) << "point " << i;
    }
  }

  std::string Total() const {return plugin_.ui_.totaldistance->text().toStdString();}
  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  mapviz::MapCanvas canvas_;
  MeasuringPlugin plugin_;

private:
  void Mouse(QEvent::Type type, const QPointF & position, Qt::MouseButton button)
  {
    QMouseEvent event(type, position, position, button, button, Qt::NoModifier);
    plugin_.eventFilter(&canvas_, &event);
  }
};
}  // namespace mapviz_plugins

using mapviz_plugins::MeasuringPluginTest;

TEST_F(MeasuringPluginTest, KeepsThePointsInPlaceWhenTheFixedFrameChanges)
{
  // The points kept their coordinates, which are elsewhere in another frame
  // (#1236).
  plugin_.SetTargetFrame("odom");
  Click(0, 0);
  Click(30, 40);
  ExpectPoints({QPointF(0, 0), QPointF(30, 40)});
  EXPECT_EQ("50.000 meters", Total());

  plugin_.SetTargetFrame("map");
  ExpectPoints({QPointF(100, 50), QPointF(60, 80)});
  EXPECT_EQ("50.000 meters", Total());

  // They can be moved and removed where they are now.
  Drag(QPointF(60, 80), QPointF(100, 90));
  ExpectPoints({QPointF(100, 50), QPointF(100, 90)});
  EXPECT_EQ("40.000 meters", Total());

  plugin_.SetTargetFrame("odom");
  ExpectPoints({QPointF(0, 0), QPointF(40, 0)});
  RightClick(40, 0);
  ExpectPoints({QPointF(0, 0)});
  EXPECT_EQ("", Total());
}

TEST_F(MeasuringPluginTest, MeasuresBetweenPointsFromDifferentFrames)
{
  // The map is flat, so how high the frames are doesn't matter.
  plugin_.SetTargetFrame("odom");
  Click(0, 0);
  plugin_.SetTargetFrame("map");
  Click(100, 80);

  ExpectPoints({QPointF(100, 50), QPointF(100, 80)});
  EXPECT_EQ("30.000 meters", Total());
}

TEST_F(MeasuringPluginTest, HidesThePointsUntilTheyCanBeTransformed)
{
  plugin_.SetTargetFrame("odom");
  Click(0, 0);
  Click(30, 40);

  plugin_.SetTargetFrame("unconnected");
  ExpectPoints({});
  EXPECT_EQ("No transform between odom and unconnected", Status());

  plugin_.SetTargetFrame("map");
  ExpectPoints({QPointF(100, 50), QPointF(60, 80)});
}

TEST_F(MeasuringPluginTest, MeasuresInMetersInWgs84)
{
  // This was shown as "20 meters" (#1236).
  plugin_.SetTargetFrame("wgs84");
  Click(-98, 10);
  Click(-98, 30);

  // A degree of latitude, on a sphere with the Earth's mean radius.
  const double degree = 6371009.0 * M_PI / 180.0;
  EXPECT_NEAR(20.0 * degree, std::stod(Total()), 0.01);
}

TEST_F(MeasuringPluginTest, HasAnIconInItsColor)
{
  // Changing a color redrew an icon that it didn't have (#1269).
  mapviz::IconWidget icon;
  icon.resize(mapviz::IconWidget::IconSize(), mapviz::IconWidget::IconSize());
  mapviz::MapvizPlugin & plugin = plugin_;
  plugin.SetIcon(&icon);
  const auto pixels_in = [&icon](const QColor & color) {
      const QImage image = icon.grab().toImage();
      int count = 0;
      for (int y = 0; y < image.height(); y++) {
        for (int x = 0; x < image.width(); x++) {
          count += image.pixelColor(x, y) == color ? 1 : 0;
        }
      }
      return count;
    };
  const QColor color(10, 200, 30);
  EXPECT_EQ(0, pixels_in(color));

  plugin.LoadConfigPlugin(YAML::Load("main_color: '" + color.name().toStdString() + "'"), "");
  plugin.DrawIcon();
  EXPECT_GT(pixels_in(color), 10);
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_measuring_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
