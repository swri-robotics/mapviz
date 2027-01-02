// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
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
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QLineEdit>
#include <QMouseEvent>
#include <QObject>
#include <QPointF>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <Qt>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/color_button.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz_plugins/draw_marker_plugin.hpp>
#include <mapviz_plugins/draw_polygon_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2_ros/buffer.hpp>
#include <visualization_msgs/msg/marker.hpp>

using geometry_msgs::msg::PolygonStamped;
using visualization_msgs::msg::Marker;

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

namespace mapviz_plugins
{
/// For the displays that draw points with the mouse, which all work the same.
template<typename Plugin>
class DrawPluginTest : public ::testing::Test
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

    // In "map", "odom" is at (100, 50) and turned to the left, so its point
    // (x, y) is at (100 - y, 50 + x).
    tf2::Quaternion left;
    left.setRPY(0.0, 0.0, M_PI / 2.0);
    AddFrame("odom", 100.0, 50.0, left);

    plugin_.SetTargetFrame("map");
    SetFrame("odom");
  }

  /// Places @p frame in "map".
  void AddFrame(const std::string & frame, double x, double y, const tf2::Quaternion & rotation)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = frame;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    plugin_.tf_buf_->setTransform(transform, "test", true);
  }

  /// A control in the display's panel.
  template<typename Control>
  Control * Find(const QString & name)
  {
    return plugin_.GetConfigWidget(nullptr)->template findChild<Control *>(name);
  }

  /// Types in the frame that the points are kept in.
  void SetFrame(const QString & frame)
  {
    auto * field = Find<QLineEdit>("frame");
    field->setText(frame);
    field->editingFinished();
  }

  /// Sends a mouse event to the display.  Returns whether the display used it,
  /// which keeps it from the map.  The canvas's view hasn't been moved, so its
  /// coordinates are those of the fixed frame.
  bool Mouse(QEvent::Type type, const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    const bool moved = type == QEvent::MouseMove;
    QMouseEvent event(
      type, position, position, moved ? Qt::NoButton : button,
      type == QEvent::MouseButtonRelease ? Qt::NoButton : button, Qt::NoModifier);
    return static_cast<QObject &>(plugin_).eventFilter(&canvas_, &event);
  }

  bool Press(const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    return Mouse(QEvent::MouseButtonPress, position, button);
  }

  bool Move(const QPointF & position) {return Mouse(QEvent::MouseMove, position);}

  bool Release(const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    return Mouse(QEvent::MouseButtonRelease, position, button);
  }

  /// Returns whether the display used the press.
  bool Click(const QPointF & position, Qt::MouseButton button = Qt::LeftButton)
  {
    const bool used = Press(position, button);
    Release(position, button);
    return used;
  }

  /// Makes the press that is held down start longer ago.
  void HoldFor(std::chrono::milliseconds duration)
  {
    plugin_.mouse_down_time_ -= duration.count();
  }

  /// Checks the points' coordinates in the frame they are kept in.
  void ExpectPoints(const std::vector<QPointF> & expected) const
  {
    Expect(expected, plugin_.vertices_);
  }

  /// Checks where the points are on the map.
  void ExpectOnMap(const std::vector<QPointF> & expected)
  {
    swri_transform_util::Transform transform;
    ASSERT_TRUE(
      plugin_.GetTransformWithoutWaiting(
        plugin_.target_frame_, Find<QLineEdit>("frame")->text().toStdString(), transform));
    std::vector<tf2::Vector3> points;
    for (const tf2::Vector3 & vertex : plugin_.vertices_) {
      points.push_back(transform * vertex);
    }
    Expect(expected, points);
  }

  /// Clicks the publish button, and returns the message that is sent.
  template<typename Message>
  typename Message::ConstSharedPtr Publish(const std::string & topic)
  {
    typename Message::ConstSharedPtr received;
    // A new subscription also gets the last message that was sent before it.
    const auto subscription = g_node->create_subscription<Message>(
      topic, rclcpp::QoS(1).transient_local(),
      [&received](typename Message::ConstSharedPtr message) {received = message;});
    Find<QLineEdit>("topic")->setText(QString::fromStdString(topic));
    Find<QPushButton>("publish")->click();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(g_node);
    for (int i = 0; i < 1000 && !received; i++) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return received;
  }

  // Outlives the plugin, which removes its event filter from it.
  mapviz::MapCanvas canvas_;
  Plugin plugin_;

private:
  static void Expect(
    const std::vector<QPointF> & expected, const std::vector<tf2::Vector3> & points)
  {
    ASSERT_EQ(expected.size(), points.size());
    for (size_t i = 0; i < expected.size(); i++) {
      EXPECT_NEAR(expected[i].x(), points[i].x(), 1e-6) << "point " << i;
      EXPECT_NEAR(expected[i].y(), points[i].y(), 1e-6) << "point " << i;
    }
  }
};

}  // namespace mapviz_plugins

using mapviz_plugins::DrawMarkerPlugin;
using mapviz_plugins::DrawPluginTest;
using mapviz_plugins::DrawPolygonPlugin;

using DrawPlugins = ::testing::Types<DrawMarkerPlugin, DrawPolygonPlugin>;
TYPED_TEST_SUITE(DrawPluginTest, DrawPlugins);

TYPED_TEST(DrawPluginTest, ClickingAddsPointsInTheChosenFrame)
{
  // The map gets these events too, since they could start moving it.
  EXPECT_FALSE(this->Click(QPointF(100, 50)));
  EXPECT_FALSE(this->Click(QPointF(100, 80)));
  EXPECT_FALSE(this->Click(QPointF(60, 80)));
  this->ExpectPoints({QPointF(0, 0), QPointF(30, 0), QPointF(30, 40)});
  this->ExpectOnMap({QPointF(100, 50), QPointF(100, 80), QPointF(60, 80)});
}

TYPED_TEST(DrawPluginTest, AClickCanMoveALittle)
{
  this->Press(QPointF(100, 50));
  EXPECT_FALSE(this->Move(QPointF(101, 51)));
  EXPECT_FALSE(this->Release(QPointF(101, 51)));
  this->ExpectOnMap({QPointF(101, 51)});
}

TYPED_TEST(DrawPluginTest, MovingTheMapAddsNoPoint)
{
  this->Press(QPointF(100, 50));
  EXPECT_FALSE(this->Move(QPointF(103, 50)));
  EXPECT_FALSE(this->Release(QPointF(103, 50)));
  this->ExpectPoints({});
}

TYPED_TEST(DrawPluginTest, HoldingTheButtonAddsNoPoint)
{
  this->Press(QPointF(100, 50));
  this->HoldFor(std::chrono::seconds(1));
  this->Release(QPointF(100, 50));
  this->ExpectPoints({});

  // The next click isn't affected.
  this->Click(QPointF(100, 50));
  this->ExpectOnMap({QPointF(100, 50)});
}

TYPED_TEST(DrawPluginTest, DraggingAPointMovesOnlyThatPoint)
{
  this->Click(QPointF(100, 50));
  this->Click(QPointF(100, 80));

  // Otherwise the map would move along.
  EXPECT_TRUE(this->Press(QPointF(100, 80)));
  EXPECT_TRUE(this->Move(QPointF(80, 70)));
  this->ExpectOnMap({QPointF(100, 50), QPointF(80, 70)});
  // For as long as it takes.
  EXPECT_TRUE(this->Move(QPointF(60, 80)));
  EXPECT_TRUE(this->Release(QPointF(50, 90)));
  this->ExpectOnMap({QPointF(100, 50), QPointF(50, 90)});
  this->ExpectPoints({QPointF(0, 0), QPointF(40, 50)});

  EXPECT_FALSE(this->Move(QPointF(10, 10)));
  this->ExpectOnMap({QPointF(100, 50), QPointF(50, 90)});
}

TYPED_TEST(DrawPluginTest, PicksTheClosestPoint)
{
  this->Click(QPointF(100, 50));
  this->Click(QPointF(120, 50));
  this->ExpectOnMap({QPointF(100, 50), QPointF(120, 50)});

  // Both are less than 15 pixels away.
  this->Press(QPointF(111, 50));
  this->Release(QPointF(130, 50));
  this->ExpectOnMap({QPointF(100, 50), QPointF(130, 50)});

  this->Press(QPointF(114, 50));
  this->Release(QPointF(110, 50));
  this->ExpectOnMap({QPointF(110, 50), QPointF(130, 50)});
}

TYPED_TEST(DrawPluginTest, RightClickingAPointRemovesIt)
{
  this->Click(QPointF(100, 50));
  this->Click(QPointF(130, 50));
  this->Click(QPointF(160, 50));

  EXPECT_TRUE(this->Click(QPointF(134, 50), Qt::RightButton));
  this->ExpectOnMap({QPointF(100, 50), QPointF(160, 50)});

  // There is no point here any more.
  EXPECT_FALSE(this->Click(QPointF(134, 50), Qt::RightButton));
  this->ExpectOnMap({QPointF(100, 50), QPointF(160, 50)});
}

TYPED_TEST(DrawPluginTest, TheMiddleButtonDoesNothing)
{
  this->Click(QPointF(100, 50));

  EXPECT_FALSE(this->Click(QPointF(100, 50), Qt::MiddleButton));
  EXPECT_FALSE(this->Click(QPointF(160, 50), Qt::MiddleButton));
  this->ExpectOnMap({QPointF(100, 50)});
}

TYPED_TEST(DrawPluginTest, IgnoresClicksWhileHidden)
{
  this->Click(QPointF(100, 50));
  this->plugin_.SetVisible(false);

  EXPECT_FALSE(this->Click(QPointF(160, 50)));
  EXPECT_FALSE(this->Click(QPointF(100, 50), Qt::RightButton));
  EXPECT_FALSE(this->Press(QPointF(100, 50)));
  EXPECT_FALSE(this->Move(QPointF(130, 50)));
  EXPECT_FALSE(this->Release(QPointF(130, 50)));
  this->ExpectOnMap({QPointF(100, 50)});

  this->plugin_.SetVisible(true);
  this->Click(QPointF(160, 50));
  this->ExpectOnMap({QPointF(100, 50), QPointF(160, 50)});
}

TYPED_TEST(DrawPluginTest, AddsNothingWithoutATransform)
{
  this->SetFrame("unconnected");
  this->Click(QPointF(100, 50));
  this->ExpectPoints({});
}

TYPED_TEST(DrawPluginTest, ADragThatLosesItsTransformLeavesThePoint)
{
  this->Click(QPointF(100, 50));
  this->Press(QPointF(100, 50));
  this->plugin_.SetTargetFrame("unconnected");
  // Still not for the map, which would jump otherwise.
  EXPECT_TRUE(this->Move(QPointF(130, 50)));
  EXPECT_TRUE(this->Release(QPointF(130, 50)));

  this->plugin_.SetTargetFrame("map");
  this->ExpectOnMap({QPointF(100, 50)});
}

TYPED_TEST(DrawPluginTest, FindsThePointsWhenTheFixedFrameChanges)
{
  this->Click(QPointF(100, 80));
  this->plugin_.SetTargetFrame("odom");
  this->ExpectOnMap({QPointF(30, 0)});

  this->Press(QPointF(30, 0));
  this->Release(QPointF(50, 10));
  this->ExpectOnMap({QPointF(50, 10)});
  EXPECT_TRUE(this->Click(QPointF(50, 10), Qt::RightButton));
  this->ExpectPoints({});
}

TYPED_TEST(DrawPluginTest, KeepsAPointUnderTheMouseInATiltedFrame)
{
  // Only x and y of the dragged point were set, so that its height was still
  // the one for where the drag started.  In a frame that is tilted, such as a
  // vehicle's on a slope, that puts the point somewhere else on the map.
  tf2::Quaternion tilt;
  tilt.setRPY(0.2, 0.3, 0.0);
  this->AddFrame("vehicle", 0.0, 0.0, tilt);
  this->SetFrame("vehicle");
  this->Click(QPointF(100, 50));
  this->ExpectOnMap({QPointF(100, 50)});

  this->Press(QPointF(100, 50));
  this->Move(QPointF(300, 200));
  this->ExpectOnMap({QPointF(300, 200)});
  this->Release(QPointF(400, 300));
  this->ExpectOnMap({QPointF(400, 300)});
}

TYPED_TEST(DrawPluginTest, ClearingEndsADrag)
{
  this->Click(QPointF(100, 50));
  this->Click(QPointF(160, 50));
  this->Press(QPointF(160, 50));
  this->template Find<QPushButton>("clear")->click();
  this->ExpectPoints({});

  EXPECT_FALSE(this->Move(QPointF(130, 50)));
  EXPECT_FALSE(this->Release(QPointF(130, 50)));
  this->ExpectPoints({});

  this->Click(QPointF(100, 50));
  this->ExpectOnMap({QPointF(100, 50)});
}

class DrawPolygonPluginTest : public DrawPluginTest<DrawPolygonPlugin> {};

TEST_F(DrawPolygonPluginTest, PublishesThePoints)
{
  Click(QPointF(100, 50));
  Click(QPointF(100, 80));
  Click(QPointF(60, 80));

  const auto polygon = Publish<PolygonStamped>("/test_draw_plugins/polygon");
  ASSERT_TRUE(polygon);
  EXPECT_EQ("odom", polygon->header.frame_id);
  ASSERT_EQ(3u, polygon->polygon.points.size());
  EXPECT_NEAR(0.0, polygon->polygon.points[0].x, 1e-4);
  EXPECT_NEAR(0.0, polygon->polygon.points[0].y, 1e-4);
  EXPECT_NEAR(30.0, polygon->polygon.points[1].x, 1e-4);
  EXPECT_NEAR(0.0, polygon->polygon.points[1].y, 1e-4);
  EXPECT_NEAR(30.0, polygon->polygon.points[2].x, 1e-4);
  EXPECT_NEAR(40.0, polygon->polygon.points[2].y, 1e-4);
}

class DrawMarkerPluginTest : public DrawPluginTest<DrawMarkerPlugin>
{
protected:
  Marker::ConstSharedPtr PublishMarker() {return Publish<Marker>("/test_draw_plugins/marker");}
};

TEST_F(DrawMarkerPluginTest, PublishesThePointsWithTheSettings)
{
  Find<QLineEdit>("marker_ns")->setText("test");
  Find<QSpinBox>("marker_id")->setValue(7);
  Find<mapviz::ColorButton>("color")->setColor(QColor(255, 0, 51));
  Find<QDoubleSpinBox>("alpha")->setValue(0.5);
  Find<QDoubleSpinBox>("scale")->setValue(2.5);
  Click(QPointF(100, 80));
  Click(QPointF(60, 80));

  const auto marker = PublishMarker();
  ASSERT_TRUE(marker);
  EXPECT_EQ("odom", marker->header.frame_id);
  EXPECT_EQ("test", marker->ns);
  EXPECT_EQ(7, marker->id);
  EXPECT_EQ(Marker::ADD, marker->action);
  EXPECT_DOUBLE_EQ(1.0, marker->pose.orientation.w);
  EXPECT_DOUBLE_EQ(2.5, marker->scale.x);
  EXPECT_DOUBLE_EQ(2.5, marker->scale.y);
  EXPECT_DOUBLE_EQ(2.5, marker->scale.z);
  EXPECT_FLOAT_EQ(1.0f, marker->color.r);
  EXPECT_FLOAT_EQ(0.0f, marker->color.g);
  EXPECT_FLOAT_EQ(0.2f, marker->color.b);
  EXPECT_FLOAT_EQ(0.5f, marker->color.a);
  ASSERT_EQ(2u, marker->points.size());
  EXPECT_NEAR(30.0, marker->points[0].x, 1e-6);
  EXPECT_NEAR(0.0, marker->points[0].y, 1e-6);
  EXPECT_NEAR(30.0, marker->points[1].x, 1e-6);
  EXPECT_NEAR(40.0, marker->points[1].y, 1e-6);
}

TEST_F(DrawMarkerPluginTest, PublishesEachShape)
{
  Click(QPointF(100, 50));
  Click(QPointF(100, 80));
  Click(QPointF(60, 80));

  struct Shape
  {
    const char * name;
    int32_t type;
    size_t points;
  };
  const std::vector<Shape> shapes = {
    {"Points", Marker::POINTS, 3},
    {"Line Strip", Marker::LINE_STRIP, 3},
    // Ends where it starts.
    {"Closed Polygon", Marker::LINE_STRIP, 4},
    {"Spheres", Marker::SPHERE_LIST, 3},
    {"Cubes", Marker::CUBE_LIST, 3},
  };
  auto * list = Find<QComboBox>("marker_type");
  ASSERT_EQ(static_cast<int>(shapes.size()), list->count());
  for (const Shape & shape : shapes) {
    SCOPED_TRACE(shape.name);
    const int index = list->findText(shape.name);
    ASSERT_GE(index, 0);
    list->setCurrentIndex(index);

    // A topic of its own, as a new subscription gets a topic's last message.
    const auto marker =
      Publish<Marker>("/test_draw_plugins/shape_" + std::to_string(index));
    ASSERT_TRUE(marker);
    EXPECT_EQ(shape.type, marker->type);
    ASSERT_EQ(shape.points, marker->points.size());
    if (shape.points == 4) {
      EXPECT_EQ(marker->points.front(), marker->points.back());
    }
  }
}

TEST_F(DrawMarkerPluginTest, PublishingWithoutPointsDeletesTheMarker)
{
  Find<QSpinBox>("marker_id")->setValue(7);
  const auto marker = PublishMarker();
  ASSERT_TRUE(marker);
  EXPECT_EQ(Marker::DELETE, marker->action);
  EXPECT_EQ(7, marker->id);
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_draw_plugins");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
