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
#include <QCoreApplication>
#include <QEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QObject>
#include <QOpenGLWidget>
#include <QPoint>
#include <QPointF>
#include <QString>
#include <QSurfaceFormat>
#include <QWheelEvent>
#include <Qt>
#include <QtGlobal>

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <initializer_list>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/canvas_context.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

namespace
{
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

void AddFrame(
  tf2_ros::Buffer & buffer, const std::string & parent, const std::string & child, double x = 0.0)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = parent;
  transform.child_frame_id = child;
  transform.transform.translation.x = x;
  transform.transform.rotation.w = 1.0;
  buffer.setTransform(transform, "test", true);
}

class TestCanvas : public mapviz::MapCanvas
{
public:
  // TransformTarget(), which calls these every frame, needs OpenGL.
  using mapviz::MapCanvas::LookUpTargetTransform;
  // Losing the OpenGL context, which calls this, needs OpenGL.
  using mapviz::MapCanvas::ReleaseDisplaysGl;
  using mapviz::MapCanvas::UpdateTargetTransform;

  /// The position shown for the mouse, @p right and @p up pixels from the
  /// center of the canvas.  The view is 1 m per pixel.
  QPointF HoverAt(int right, int up)
  {
    QPointF shown;
    const auto connection = QObject::connect(
      this, &mapviz::MapCanvas::Hover, [&shown](double x, double y, double) {
        shown = QPointF(x, y);
      });
    const QPointF position(width() / 2.0 + right, height() / 2.0 - up);
    QMouseEvent event(
      QEvent::MouseMove, position, position, Qt::NoButton, Qt::NoButton, Qt::NoModifier);
    mouseMoveEvent(&event);
    QObject::disconnect(connection);
    return shown;
  }

  /// Sends a mouse event at a place in pixels, right and up from the center.
  void Mouse(
    QEvent::Type type, double right, double up, Qt::MouseButton button, Qt::MouseButtons held)
  {
    const QPointF position(width() / 2.0 + right, height() / 2.0 - up);
    QMouseEvent event(type, position, position, button, held, Qt::NoModifier);
    QCoreApplication::sendEvent(this, &event);
  }

  void Press(Qt::MouseButton button, double right, double up)
  {
    held_ |= button;
    Mouse(QEvent::MouseButtonPress, right, up, button, held_);
  }

  void Move(double right, double up)
  {
    Mouse(QEvent::MouseMove, right, up, Qt::NoButton, held_);
  }

  void Release(Qt::MouseButton button, double right, double up)
  {
    held_ &= ~Qt::MouseButtons(button);
    Mouse(QEvent::MouseButtonRelease, right, up, button, held_);
  }

  /// Scrolls by @p angle, in eighths of a degree.  One notch of an ordinary
  /// mouse wheel is 120.
  void Scroll(int angle)
  {
    const QPointF position(width() / 2.0, height() / 2.0);
    QWheelEvent event(
      position, position, QPoint(), QPoint(0, angle), Qt::NoButton, Qt::NoModifier,
      Qt::NoScrollPhase, false);
    wheelEvent(&event);
  }

private:
  Qt::MouseButtons held_ = Qt::NoButton;
};

/// A display that doesn't keep the canvas itself.
class TestPlugin : public mapviz::MapvizPlugin
{
public:
  using MapvizPlugin::Initialize;

  bool Initialize(QOpenGLWidget *) override
  {
    canvas_when_initialized = canvas_;
    return true;
  }
  void Shutdown() override {}
  void ReleaseGl() override {++releases;}
  bool event(QEvent * event) override
  {
    if (event->type() == QEvent::KeyPress) {
      keys += static_cast<QKeyEvent *>(event)->text().toStdString();
    }
    return MapvizPlugin::event(event);
  }
  void PrintError(const std::string &) override {}
  void PrintInfo(const std::string &) override {}
  void PrintWarning(const std::string &) override {}

  QOpenGLWidget * canvas_when_initialized = nullptr;
  int releases = 0;
  std::string keys;

protected:
  void Draw(double, double, double) override {}
  void Transform() override {}
  void LoadConfig(const YAML::Node &, const std::string &) override {}
  void SaveConfig(YAML::Emitter &, const std::string &) override {}
};
}  // namespace

TEST(MapCanvas, LogsAFailingTargetTransformSparingly)
{
  // With the target frame in a TF loop, every frame drawn logged the name of
  // every frame in the tree.
  auto buffer = std::make_shared<tf2_ros::Buffer>(
    std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
  AddFrame(*buffer, "a", "b");
  AddFrame(*buffer, "b", "a");
  for (int i = 0; i < 100; ++i) {
    AddFrame(*buffer, "map", "frame_" + std::to_string(i));
  }

  TestCanvas canvas;
  canvas.InitializeTf(buffer);
  canvas.SetFixedFrame("map");
  canvas.SetTargetFrame("a");

  const rcutils_logging_output_handler_t previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(CountLog);
  for (int i = 0; i < 100; ++i) {
    EXPECT_FALSE(canvas.LookUpTargetTransform());
  }
  rcutils_logging_set_output_handler(previous);

  // A slow machine may take more than a second, and log a few times.
  EXPECT_GE(g_logged_lines, 1u);
  EXPECT_LT(g_logged_lines, 20u);
  EXPECT_LT(g_logged_bytes, 600u * g_logged_lines);
}

TEST(MapCanvas, ShowsTheMousePositionWithoutATargetFrame)
{
  // The transform wasn't set until a target frame was found, so this was made
  // from whatever was in memory (#1225).
  TestCanvas canvas;
  canvas.resize(200, 100);
  EXPECT_EQ(QPointF(30, 20), canvas.HoverAt(30, 20));
}

TEST(MapCanvas, ShowsTheMousePositionAfterTheTargetFrameIsGone)
{
  auto buffer = std::make_shared<tf2_ros::Buffer>(
    std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
  AddFrame(*buffer, "map", "robot", 100.0);

  TestCanvas canvas;
  canvas.resize(200, 100);
  canvas.InitializeTf(buffer);
  canvas.SetFixedFrame("map");

  // The map is drawn in the fixed frame without a target frame, but the
  // position was still relative to the last one (#1225).
  for (const char * gone : {"<none>", "", "missing"}) {
    SCOPED_TRACE(gone);
    canvas.SetTargetFrame("robot");
    canvas.UpdateTargetTransform();
    EXPECT_EQ(QPointF(130, 20), canvas.HoverAt(30, 20));

    canvas.SetTargetFrame(gone);
    canvas.UpdateTargetTransform();
    EXPECT_EQ(QPointF(30, 20), canvas.HoverAt(30, 20));
  }
}

TEST(MapCanvas, ZoomsAsFarInSmallScrollStepsAsInOne)
{
  // Steps of less than a degree were ignored, and others were rounded down to
  // a whole degree, so scrolling slowly on a touchpad didn't zoom (#1365).
  for (const int direction : {1, -1}) {
    TestCanvas notch;
    const float original = notch.ViewScale();
    notch.Scroll(direction * 120);
    // Scrolling up zooms in.
    EXPECT_EQ(direction > 0, notch.ViewScale() < original);
    for (const int step : {1, 4, 12}) {
      SCOPED_TRACE(direction * step);
      TestCanvas smooth;
      for (int scrolled = 0; scrolled < 120; scrolled += step) {
        smooth.Scroll(direction * step);
      }
      EXPECT_NEAR(notch.ViewScale(), smooth.ViewScale(), 1e-4f * original);
    }
  }
}

TEST(MapCanvas, StaysWithinTheScaleLimits)
{
  TestCanvas canvas;
  canvas.SetMinViewScale(0.5f);
  canvas.SetMaxViewScale(4.0f);
  canvas.Scroll(120 * 100);
  EXPECT_FLOAT_EQ(0.5f, canvas.ViewScale());
  canvas.Scroll(-120 * 100);
  EXPECT_FLOAT_EQ(4.0f, canvas.ViewScale());

  // A new limit applies right away, and one past the other is ignored.
  canvas.SetMaxViewScale(2.0f);
  EXPECT_FLOAT_EQ(2.0f, canvas.ViewScale());
  canvas.SetMinViewScale(3.0f);
  EXPECT_FLOAT_EQ(0.5f, canvas.MinViewScale());
}

TEST(MapCanvas, MovesTheMapWithTheMouse)
{
  for (const Qt::MouseButton button : {Qt::LeftButton, Qt::MiddleButton}) {
    SCOPED_TRACE(button);
    TestCanvas canvas;
    canvas.resize(200, 100);
    canvas.SetViewScale(2.0f);
    canvas.Press(button, 10, 10);
    canvas.Move(20, 5);
    canvas.Move(40, -5);
    canvas.Release(button, 40, -5);
    // 30 pixels right and 15 down, at 2 m per pixel.
    EXPECT_FLOAT_EQ(60.0f, canvas.OffsetX());
    EXPECT_FLOAT_EQ(-30.0f, canvas.OffsetY());
    // What was under the mouse still is.
    EXPECT_EQ(QPointF(20, 20), canvas.HoverAt(40, -5));

    // It doesn't follow the mouse afterward, and the next drag adds to it.
    canvas.Move(0, 0);
    canvas.Press(button, 0, 0);
    canvas.Move(-10, 0);
    canvas.Release(button, -10, 0);
    EXPECT_FLOAT_EQ(40.0f, canvas.OffsetX());
    EXPECT_FLOAT_EQ(-30.0f, canvas.OffsetY());
    EXPECT_FLOAT_EQ(2.0f, canvas.ViewScale());
  }
}

TEST(MapCanvas, KeepsTheMapInPlaceWhileADisplayUsesTheMouse)
{
  TestCanvas canvas;
  canvas.resize(200, 100);
  canvas.setCanvasAbleToMove(false);
  for (const Qt::MouseButton button : {Qt::LeftButton, Qt::RightButton}) {
    canvas.Press(button, 0, 0);
    canvas.Move(30, 20);
    canvas.Release(button, 30, 20);
  }
  EXPECT_FLOAT_EQ(0.0f, canvas.OffsetX());
  EXPECT_FLOAT_EQ(0.0f, canvas.OffsetY());
  EXPECT_FLOAT_EQ(1.0f, canvas.ViewScale());
}

TEST(MapCanvas, KeepsADragWhenAnotherButtonIsPressed)
{
  // The map jumped back to where the drag began.
  TestCanvas canvas;
  canvas.resize(200, 100);
  canvas.Press(Qt::LeftButton, 0, 0);
  canvas.Move(30, 20);
  canvas.Press(Qt::RightButton, 30, 20);
  canvas.Release(Qt::RightButton, 30, 20);
  canvas.Release(Qt::LeftButton, 30, 20);
  EXPECT_FLOAT_EQ(30.0f, canvas.OffsetX());
  EXPECT_FLOAT_EQ(20.0f, canvas.OffsetY());
}

TEST(MapCanvas, ZoomsWithTheRightButton)
{
  // Dragging up zooms in, and down zooms out.
  for (const int direction : {1, -1}) {
    SCOPED_TRACE(direction);
    TestCanvas canvas;
    canvas.resize(200, 100);
    canvas.Press(Qt::RightButton, 0, 0);
    canvas.Move(0, direction * 10);
    canvas.Move(0, direction * 20);
    canvas.Release(Qt::RightButton, 0, direction * 20);
    EXPECT_NEAR(std::pow(1.1, -2 * direction), canvas.ViewScale(), 1e-4);
    EXPECT_FLOAT_EQ(0.0f, canvas.OffsetX());
    EXPECT_FLOAT_EQ(0.0f, canvas.OffsetY());

#if QT_VERSION >= 0x060000
    // With display scaling, the mouse moves by fractions of a pixel.  Those
    // were rounded, so dragging up slowly didn't zoom at all.
    TestCanvas smooth;
    smooth.resize(200, 100);
    smooth.Press(Qt::RightButton, 0, 0);
    for (int step = 1; step <= 40; step++) {
      smooth.Move(0, direction * step / 2.0);
    }
    EXPECT_NEAR(canvas.ViewScale(), smooth.ViewScale(), 1e-4);
#endif
  }
}

TEST(MapCanvas, GoesBackToTheStart)
{
  TestCanvas canvas;
  canvas.resize(200, 100);
  canvas.Press(Qt::LeftButton, 0, 0);
  canvas.Move(30, 20);
  canvas.Release(Qt::LeftButton, 30, 20);
  canvas.Scroll(120);
  canvas.ResetLocation();
  EXPECT_FLOAT_EQ(0.0f, canvas.OffsetX());
  EXPECT_FLOAT_EQ(0.0f, canvas.OffsetY());
  EXPECT_FLOAT_EQ(1.0f, canvas.ViewScale());
}

TEST(MapCanvas, PassesKeysToEveryDisplay)
{
  TestCanvas canvas;
  const auto first = std::make_shared<TestPlugin>();
  const auto second = std::make_shared<TestPlugin>();
  canvas.AddPlugin(first, 0);
  canvas.AddPlugin(second, 1);
  QKeyEvent press(QEvent::KeyPress, Qt::Key_A, Qt::NoModifier, "a");
  QCoreApplication::sendEvent(&canvas, &press);
  EXPECT_EQ("a", first->keys);
  EXPECT_EQ("a", second->keys);
}

TEST(MapCanvas, HidesTheMousePositionWhenTheMouseLeaves)
{
  TestCanvas canvas;
  double shown_scale = -1.0;
  QObject::connect(
    &canvas, &mapviz::MapCanvas::Hover, [&shown_scale](double, double, double scale) {
      shown_scale = scale;
    });
  canvas.Move(0, 0);
  EXPECT_EQ(1.0, shown_scale);
  QEvent leave(QEvent::Leave);
  QCoreApplication::sendEvent(&canvas, &leave);
  // Which is what mapviz hides it for.
  EXPECT_EQ(0.0, shown_scale);
}

TEST(MapvizPlugin, GetsTheCanvasBeforeItIsInitialized)
{
  // Displays had to keep it themselves.  Five didn't, and drew their lines and
  // points too thin on HiDPI screens, whose scale is the canvas's (#1332).
  TestCanvas canvas;
  TestPlugin plugin;
  EXPECT_TRUE(plugin.Initialize(nullptr, nullptr, nullptr, &canvas));
  EXPECT_EQ(&canvas, plugin.canvas_when_initialized);
}

TEST(CanvasContext, IsNotCurrentWithoutAContextToMakeCurrent)
{
  // Displays use it while starting up and shutting down, when the canvas may
  // not have a context yet, or there may be no canvas.
  EXPECT_FALSE(mapviz::CanvasContext(nullptr).Current());
  QOpenGLWidget never_shown;
  EXPECT_FALSE(mapviz::CanvasContext(&never_shown).Current());
}

TEST(MapCanvas, HasEveryDisplayReleaseItsOpenGlObjects)
{
  // Displays kept using their textures and buffers from the old context when the
  // canvas got another one, which crashed some of them (#1336).
  TestCanvas canvas;
  const auto first = std::make_shared<TestPlugin>();
  const auto second = std::make_shared<TestPlugin>();
  canvas.AddPlugin(first, 0);
  canvas.AddPlugin(second, 1);
  canvas.ReleaseDisplaysGl();
  EXPECT_EQ(1, first->releases);
  EXPECT_EQ(1, second->releases);

  canvas.RemovePlugin(first);
  canvas.ReleaseDisplaysGl();
  EXPECT_EQ(1, first->releases);
  EXPECT_EQ(2, second->releases);
}

TEST(MapCanvas, HasWindowsUseDesktopOpenGl)
{
  // On Wayland, windows used OpenGL ES, which can't share textures with the
  // canvas, so a flipped copy of the window was drawn in place of the map.
  const QSurfaceFormat original = QSurfaceFormat::defaultFormat();

  QSurfaceFormat::setDefaultFormat(QSurfaceFormat());
  {
    TestCanvas canvas;
    EXPECT_EQ(QSurfaceFormat::OpenGL, canvas.format().renderableType());
    EXPECT_EQ(QSurfaceFormat::OpenGL, QSurfaceFormat::defaultFormat().renderableType());
  }

  // An application's own choice, such as rqt's, is kept.
  QSurfaceFormat chosen;
  chosen.setRenderableType(QSurfaceFormat::OpenGLES);
  QSurfaceFormat::setDefaultFormat(chosen);
  {
    TestCanvas canvas;
    EXPECT_EQ(QSurfaceFormat::OpenGLES, QSurfaceFormat::defaultFormat().renderableType());
  }

  QSurfaceFormat::setDefaultFormat(original);
}

int main(int argc, char ** argv)
{
  // The canvas is a widget, so a QApplication has to exist first.  The test
  // runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
