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

// Draws the Robot Model display on a real OpenGL canvas, and looks at the picture.

#include <gtest/gtest.h>
#include <QApplication>
#include <QCheckBox>
#include <QColor>
#include <QCoreApplication>
#include <QDoubleSpinBox>
#include <QImage>
#include <QLabel>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QSize>
#include <QString>
#include <QTemporaryDir>
#include <QVBoxLayout>
#include <QWidget>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/canvas_context.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/test_support/virtual_display.hpp>
#include <mapviz_plugins/robot_model_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/buffer.hpp>
#include "ui_robot_model_config.h"  // NOLINT(build/include_subdir)

// IWYU pragma: no_include <compare>

namespace
{
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

rclcpp::Node::SharedPtr g_node;

// The canvas, in pixels, and the size of a pixel in meters.
constexpr int kWidth = 300;
constexpr int kHeight = 200;
constexpr double kScale = 0.05;

// The canvas also draws two lines from the center, 20 m right and up, which are in the
// way at 0 pixels where there's no robot.

// Sides get no light from above, only 35% ambient light.
const QColor kRed(255, 0, 0);
const QColor kDarkRed(89, 0, 0);
const QColor kYellow(255, 255, 0);
const QColor kDarkYellow(89, 89, 0);
const QColor kGreen(0, 255, 0);
const QColor kBlue(0, 0, 255);
const QColor kBackground(255, 255, 255);

/// A box @p size long, wide and high with its center at @p center.
std::string Box(const std::string & size, const std::string & center, const std::string & color)
{
  std::string xml = "<visual><origin xyz='" + center + "'/><geometry><box size='" + size;
  xml += "'/></geometry><material name='" + color + "'><color rgba='" + color;
  return xml + "'/></material></visual>";
}

std::string Robot(const std::string & visuals)
{
  return "<robot name='robot'><link name='base_link'>" + visuals + "</link></robot>";
}

/// A red body 4 m long, 2 m wide and 1 m high, with a yellow cube on its front and
/// a blue box inside.
std::string RedRobot()
{
  return Robot(
    Box("1 1 1", "1.5 0 1.5", "1 1 0 1") + Box("4 2 1", "0 0 0.5", "1 0 0 1") +
    Box("0.5 0.5 0.2", "-1 0 0.5", "0 0 1 1"));
}

/// Twice as long as the red robot.
std::string GreenRobot() {return Robot(Box("8 2 1", "0 0 0.5", "0 1 0 1"));}

bool Similar(const QColor & a, const QColor & b)
{
  constexpr int kTolerance = 3;
  return std::abs(a.red() - b.red()) <= kTolerance &&
         std::abs(a.green() - b.green()) <= kTolerance &&
         std::abs(a.blue() - b.blue()) <= kTolerance;
}

std::string Name(const QColor & color) {return color.name().toStdString();}
}  // namespace

namespace mapviz_plugins
{
class RobotModelPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (QApplication::platformName() == "offscreen") {
      GTEST_SKIP() << "OpenGL needs a display.  Install Xvfb to run this.";
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    // Nothing here waits for a transform.
    tf_buffer_->setUsingDedicatedThread(true);
    tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(g_node, tf_buffer_);

    canvas_ = std::make_unique<mapviz::MapCanvas>();
    canvas_->InitializeTf(tf_buffer_);
    canvas_->SetBackground(kBackground);
    canvas_->SetFixedFrame("map");
    canvas_->resize(kWidth, kHeight);
    canvas_->SetViewScale(kScale);
    canvas_->show();
    ASSERT_TRUE(
      WaitUntil([this] {return mapviz::CanvasContext(canvas_.get()).Current();})) <<
      "There is no OpenGL.";
    // Let Qt make what it needs itself.
    DrawFrames(5);
    textures_before_ = Textures();
    buffers_before_ = Buffers();
  }

  void TearDown() override
  {
    if (canvas_ == nullptr) {
      return;
    }
    if (plugin_ != nullptr) {
      CloseDisplay();
    }
    EXPECT_EQ(textures_before_, Textures()) << "It didn't free all of its textures.";
    EXPECT_EQ(buffers_before_, Buffers()) << "It didn't free all of its buffers.";
  }

  /// Adds a display on top of those there are, and uses it from now on.
  void OpenDisplay()
  {
    plugin_ = std::make_shared<RobotModelPlugin>();
    plugin_->SetNode(*g_node);
    plugin_->SetTargetFrame("map");
    static_cast<mapviz::MapvizPlugin &>(*plugin_).Initialize(
      tf_buffer_, nullptr, tf_manager_, canvas_.get());
    canvas_->AddPlugin(plugin_, 0);
  }

  void CloseDisplay()
  {
    canvas_->RemovePlugin(plugin_);
    plugin_.reset();
  }

  /// Opens the display with @p urdf at the center of the map.
  void OpenDisplay(const std::string & urdf)
  {
    PlaceFrame("base_link", 0.0, 0.0);
    OpenDisplay();
    Load(urdf);
  }

  std::string Write(const std::string & name, const std::string & data)
  {
    const std::string path = dir_.path().toStdString() + "/" + name;
    std::ofstream(path, std::ios::binary) << data;
    return path;
  }

  /// Loads a robot like someone who types the name of a file.
  void Load(const std::string & urdf)
  {
    LoadFile(Write("robot_" + std::to_string(files_++) + ".urdf", urdf));
  }

  void LoadFile(const std::string & path)
  {
    YAML::Node config;
    config["source_type"] = 1;
    config["file_path"] = path;
    config["alpha"] = plugin_->ui_.alpha->value();
    config["render_25d"] = plugin_->ui_.render_25d->isChecked();
    plugin_->LoadConfigPlugin(config, "");
  }

  /// A robot that is a level square of 4 m, with a texture on it that is red at the
  /// top left, green at the top right, blue at the bottom left and yellow at the
  /// bottom right.  It is tinted with @p material, if there's one.
  std::string TexturedRobot(const std::string & material = "")
  {
    // OpenGL expects rows of pixels to be padded to 4 bytes, unless it's told.
    constexpr int kSide = 10;
    QImage image(kSide, kSide, QImage::Format_RGB32);
    for (int y = 0; y < kSide; y++) {
      for (int x = 0; x < kSide; x++) {
        const bool left = x < kSide / 2;
        const QColor color = y < kSide / 2 ? (left ? kRed : kGreen) : (left ? kBlue : kYellow);
        image.setPixelColor(x, y, color);
      }
    }
    EXPECT_TRUE(image.save(dir_.path() + "/skin.png"));
    Write("skin.mtl", "newmtl skin\nKd 1 1 1\nmap_Kd skin.png\n");
    const std::string mesh = Write(
      "skin.obj",
      "mtllib skin.mtl\nv -2 -2 0\nv 2 -2 0\nv 2 2 0\nv -2 2 0\n"
      "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nusemtl skin\nf 1/1 2/2 3/3 4/4\n");
    return Robot(
      "<visual><geometry><mesh filename='file://" + mesh + "'/></geometry>" + material +
      "</visual>");
  }

  /// Places @p frame on the map, turned left by @p yaw after tipping it by @p pitch.
  void PlaceFrame(
    const std::string & frame, double x, double y, double yaw = 0.0, double pitch = 0.0)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = frame;
    transform.transform.translation.x = x;
    transform.transform.translation.y = y;
    tf2::Quaternion rotation;
    rotation.setRPY(0.0, pitch, yaw);
    transform.transform.rotation.x = rotation.x();
    transform.transform.rotation.y = rotation.y();
    transform.transform.rotation.z = rotation.z();
    transform.transform.rotation.w = rotation.w();
    tf_buffer_->setTransform(transform, "test", true);
  }

  void Render25d(bool on) {plugin_->ui_.render_25d->setChecked(on);}

  void SetAlpha(double alpha) {plugin_->ui_.alpha->setValue(alpha);}

  std::string Status() const {return plugin_->ui_.status->text().toStdString();}

  void DrawFrame()
  {
    QCoreApplication::processEvents();
    picture_ = canvas_->grabFramebuffer();
  }

  void DrawFrames(int count)
  {
    for (int i = 0; i < count; i++) {
      DrawFrame();
    }
  }

  /// Draws frames until @p done, or returns false after a while.
  bool WaitUntil(const std::function<bool()> & done)
  {
    const auto end = std::chrono::steady_clock::now() + 20s;
    while (std::chrono::steady_clock::now() < end) {
      DrawFrame();
      if (done()) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return false;
  }

  /// Draws frames until the image of the robot from above is as it should stay.
  void Settle()
  {
    int quiet = 0;
    EXPECT_TRUE(
      WaitUntil(
        [this, &quiet] {
          const std::lock_guard<std::mutex> lock(plugin_->bake_result_mutex_);
          const bool busy = plugin_->bake_in_progress_ || plugin_->pending_bake_.ready;
          quiet = busy ? 0 : quiet + 1;
          return quiet == 5;
        }));
  }

  /// The color in the last frame, in pixels to the right of the center and up.
  QColor At(int right, int up) const
  {
    return picture_.pixelColor(kWidth / 2 + right, kHeight / 2 - up);
  }

  void ExpectColor(const QColor & expected, int right, int up) const
  {
    EXPECT_TRUE(Similar(expected, At(right, up))) <<
      "Expected " << Name(expected) << " but got " << Name(At(right, up)) << " at " << right <<
      ", " << up;
  }

  /// The size of the image that the robot is drawn from, when it's drawn from above.
  QSize ImageSize()
  {
    const mapviz::CanvasContext context(canvas_.get());
    if (plugin_->display_texture_ == 0) {
      return {0, 0};
    }
    GLint width = 0;
    GLint height = 0;
    glBindTexture(GL_TEXTURE_2D, plugin_->display_texture_);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_WIDTH, &width);
    glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_HEIGHT, &height);
    glBindTexture(GL_TEXTURE_2D, 0);
    return {width, height};
  }

  GLuint Image() const {return plugin_->display_texture_;}

  /// How many textures there are in OpenGL.
  int Textures()
  {
    const mapviz::CanvasContext context(canvas_.get());
    int count = 0;
    for (GLuint id = 1; id < 2000; id++) {
      count += glIsTexture(id);
    }
    return count;
  }

  int Buffers()
  {
    const mapviz::CanvasContext context(canvas_.get());
    int count = 0;
    for (GLuint id = 1; id < 2000; id++) {
      count += QOpenGLContext::currentContext()->functions()->glIsBuffer(id);
    }
    return count;
  }

  const QTemporaryDir dir_;
  int files_ = 0;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  swri_transform_util::TransformManagerPtr tf_manager_;
  std::unique_ptr<mapviz::MapCanvas> canvas_;
  std::shared_ptr<RobotModelPlugin> plugin_;
  QImage picture_;
  int textures_before_ = 0;
  int buffers_before_ = 0;
};
}  // namespace mapviz_plugins

using mapviz_plugins::RobotModelPluginTest;

TEST_F(RobotModelPluginTest, DrawsTheRobotFromAbove)
{
  OpenDisplay(RedRobot());
  Settle();
  // The higher parts hide the lower ones, whatever their order.
  ExpectColor(kRed, 0, 10);
  ExpectColor(kYellow, 30, 0);
  ExpectColor(kRed, 30, 15);
  ExpectColor(kRed, -20, 0);
  ExpectColor(kRed, -37, 17);
  ExpectColor(kBackground, -43, 0);
  ExpectColor(kBackground, 0, -23);
  EXPECT_EQ("OK", Status());

  PlaceFrame("base_link", 2.0, 1.0, M_PI / 2.0);
  DrawFrame();
  ExpectColor(kYellow, 40, 50);
  ExpectColor(kRed, 40, 10);
  ExpectColor(kRed, 23, 20);
  ExpectColor(kBackground, 17, 20);
  ExpectColor(kBackground, 40, -23);

  SetAlpha(0.5);
  DrawFrame();
  ExpectColor(QColor(255, 255, 128), 40, 50);
  ExpectColor(QColor(255, 128, 128), 40, 10);

  SetAlpha(0.0);
  DrawFrame();
  ExpectColor(kBackground, 40, 10);
}

TEST_F(RobotModelPluginTest, DrawsEveryShape)
{
  const std::string color = "<material name='c'><color rgba='0 0 1 1'/></material></visual>";
  OpenDisplay(
    Robot(
      "<visual><origin xyz='-3 0 0'/><geometry><cylinder radius='1' length='2'/></geometry>" +
      color + "<visual><origin xyz='3 0 0'/><geometry><sphere radius='1'/></geometry>" + color));
  for (const bool render_25d : {false, true}) {
    SCOPED_TRACE(render_25d);
    canvas_->SetLean(0.0);
    Render25d(render_25d);
    Settle();
    // The top of a cylinder is level.
    for (const auto & [right, up] : {std::pair(0, 0), std::pair(17, 0), std::pair(0, -17)}) {
      ExpectColor(kBlue, -60 + right, up);
    }
    ExpectColor(kBackground, -60 + 16, 16);
    // A ball is darker to the sides.
    EXPECT_GT(At(60, 0).blue(), 245);
    EXPECT_NEAR(255 * (0.35 + 0.65 * std::sqrt(0.75)), At(60 + 10, 0).blue(), 8);
    EXPECT_NEAR(255 * (0.35 + 0.65 * std::sqrt(0.75)), At(60, 10).blue(), 8);
    ExpectColor(kBackground, 60 + 16, 16);
    EXPECT_EQ("OK", Status());
  }
}

TEST_F(RobotModelPluginTest, DrawsTextures)
{
  OpenDisplay(TexturedRobot());
  for (const bool render_25d : {false, true, false}) {
    SCOPED_TRACE(render_25d);
    Render25d(render_25d);
    Settle();
    ExpectColor(kRed, -20, 20);
    ExpectColor(kGreen, 20, 20);
    ExpectColor(kBlue, -20, -20);
    ExpectColor(kYellow, 20, -20);
    ExpectColor(kBackground, 43, 10);
  }

  Load(TexturedRobot("<material name='dim'><color rgba='0.5 1 1 1'/></material>"));
  for (const bool render_25d : {false, true}) {
    SCOPED_TRACE(render_25d);
    Render25d(render_25d);
    Settle();
    ExpectColor(QColor(128, 0, 0), -20, 20);
    ExpectColor(QColor(128, 255, 0), 20, -20);
  }
}

TEST_F(RobotModelPluginTest, MakesTheImageAgainAfterZooming)
{
  OpenDisplay(RedRobot());
  Settle();
  // 1.5 pixels for each one on the screen, with a margin of 2% on each side.
  EXPECT_EQ(QSize(124, 62), ImageSize());

  // Not for a small change.
  const GLuint image = Image();
  canvas_->SetViewScale(kScale / 1.4);
  Settle();
  EXPECT_EQ(image, Image());
  EXPECT_EQ(QSize(124, 62), ImageSize());

  canvas_->SetViewScale(kScale / 2.0);
  Settle();
  EXPECT_EQ(QSize(249, 124), ImageSize());

  // At most 1.5 times the canvas.
  canvas_->SetViewScale(kScale / 10.0);
  Settle();
  EXPECT_EQ(QSize(450, 225), ImageSize());
  const GLuint largest = Image();
  canvas_->SetViewScale(kScale / 20.0);
  Settle();
  EXPECT_EQ(largest, Image());

  // Unless the canvas grows.
  canvas_->resize(2 * kWidth, 2 * kHeight);
  Settle();
  EXPECT_EQ(QSize(900, 450), ImageSize());
  canvas_->resize(kWidth, kHeight);

  canvas_->SetViewScale(kScale);
  Settle();
  EXPECT_EQ(QSize(124, 62), ImageSize());
}

TEST_F(RobotModelPluginTest, MakesASmallImageWhileOutOfView)
{
  canvas_->SetViewScale(0.01);
  OpenDisplay(RedRobot());
  Settle();
  EXPECT_EQ(QSize(450, 225), ImageSize());

  for (const auto & [x, y] : {std::pair(20.0f, 0.0f), std::pair(0.0f, -20.0f)}) {
    SCOPED_TRACE(x);
    canvas_->SetOffsetX(x);
    canvas_->SetOffsetY(y);
    Settle();
    EXPECT_EQ(QSize(255, 127), ImageSize());

    canvas_->SetOffsetX(0.0f);
    canvas_->SetOffsetY(0.0f);
    Settle();
    EXPECT_EQ(QSize(450, 225), ImageSize());
  }
}

TEST_F(RobotModelPluginTest, StaysSharpOnATurnedMap)
{
  // The view is 3 m wide and 2 m high, and its right is along the map's y axis.
  canvas_->SetViewScale(0.01);
  PlaceFrame("viewer", 0.0, 0.0, M_PI / 2.0);
  canvas_->SetTargetFrame("viewer");
  OpenDisplay(RedRobot());
  PlaceFrame("base_link", 0.0, 2.2);
  Settle();
  ExpectColor(kRed, 130, 0);
  EXPECT_EQ(QSize(450, 225), ImageSize());
}

TEST_F(RobotModelPluginTest, OnlyDrawsTheCurrentRobot)
{
  OpenDisplay(RedRobot());
  Settle();
  ExpectColor(kRed, -30, 0);

  // The old one stays until there's an image of the new one.  A description can be
  // published again and again, and the robot shouldn't flicker.
  Load(GreenRobot());
  EXPECT_TRUE(
    WaitUntil(
      [this] {
        EXPECT_FALSE(Similar(kBackground, At(-30, 0)));
        // The new one has its own size from the start.
        EXPECT_EQ(Similar(kGreen, At(-30, 0)), Similar(kGreen, At(-70, 10)));
        return Similar(kGreen, At(-30, 0)) || HasFailure();
      }));

  // Replace one while its image is being made.
  for (int i = 0; i < 10; i++) {
    Load(RedRobot());
    DrawFrame();
    Load(GreenRobot());
    Settle();
    ExpectColor(kGreen, -30, 0);
  }

  // Seen from above, there is nothing of a wall, or of a surface that faces down.
  const std::vector<std::string> triangles = {
    "v 0 0 0\nv 2 0 0\nv 0 0 2\n", "v 0 0 0\nv 0 2 0\nv 2 0 0\n"};
  for (const std::string & triangle : triangles) {
    const std::string mesh = Write("triangle.obj", triangle + "f 1 2 3\n");
    Load(GreenRobot());
    Settle();
    ExpectColor(kGreen, -30, 0);
    Load(
      Robot("<visual><geometry><mesh filename='file://" + mesh + "'/></geometry></visual>"));
    Settle();
    ExpectColor(kBackground, -30, 0);
    ExpectColor(kBackground, 10, 10);
  }
}

TEST_F(RobotModelPluginTest, FreesTheImageOfARobotThatIsGone)
{
  OpenDisplay(TexturedRobot());
  for (const bool render_25d : {false, true}) {
    SCOPED_TRACE(render_25d);
    Load(TexturedRobot());
    Render25d(render_25d);
    Settle();
    ExpectColor(kRed, -20, 20);
    EXPECT_LT(textures_before_, Textures());

    LoadFile("");
    DrawFrame();
    ExpectColor(kBackground, -20, 20);
    EXPECT_EQ(textures_before_, Textures());
  }
}

TEST_F(RobotModelPluginTest, DoesNotPileUpTextures)
{
  OpenDisplay(TexturedRobot());
  Settle();
  const int textures = Textures();
  for (int i = 0; i < 10; i++) {
    Load(TexturedRobot());
    // Replace some before their image is made, and while it is.
    if (i % 3 == 1) {
      DrawFrame();
    } else if (i % 3 == 2) {
      canvas_->SetViewScale(kScale * (i % 2 + 1));
      Settle();
    }
    Render25d(i % 4 == 0);
  }
  Render25d(false);
  Settle();
  ExpectColor(kRed, -10, 10);
  EXPECT_EQ(textures, Textures());
}

TEST_F(RobotModelPluginTest, LeansIn25d)
{
  canvas_->SetLean(0.6);
  OpenDisplay(RedRobot());
  Render25d(true);
  Settle();
  EXPECT_EQ("OK", Status());
  // The top of the body, 1 m up, is drawn 0.6 m up the screen, and the top of the
  // cube, 2 m up, 1.2 m.  The sides toward the viewer are below them.
  ExpectColor(kRed, -20, 30);
  ExpectColor(kBackground, -20, 34);
  ExpectColor(kRed, -20, -6);
  ExpectColor(kDarkRed, -20, -10);
  ExpectColor(kDarkRed, -20, -18);
  ExpectColor(kBackground, -20, -22);
  ExpectColor(kYellow, 30, 32);
  ExpectColor(kYellow, 30, 16);
  ExpectColor(kDarkYellow, 30, 12);
  ExpectColor(kDarkYellow, 30, 4);
  ExpectColor(kRed, 30, 0);

  // On a turned map it still leans up the screen.  The front is at the bottom.
  PlaceFrame("viewer", 0.0, 0.0, M_PI / 2.0);
  canvas_->SetTargetFrame("viewer");
  DrawFrame();
  ExpectColor(kYellow, 0, -6);
  ExpectColor(kDarkYellow, 0, -24);
  ExpectColor(kRed, 5, 50);
  ExpectColor(kBackground, 5, 54);
  ExpectColor(kDarkRed, 15, -34);

  // Only the top surface is see-through, not what it hides.
  canvas_->SetTargetFrame("<none>");
  SetAlpha(0.5);
  DrawFrame();
  ExpectColor(QColor(255, 128, 128), -20, 0);
  ExpectColor(QColor(172, 128, 128), -20, -14);
  ExpectColor(QColor(255, 255, 128), 30, 20);
  SetAlpha(0.0);
  DrawFrame();
  ExpectColor(kBackground, -20, 0);
  SetAlpha(1.0);

  // Its lowest point is on the ground, wherever the root link is.
  Load(Robot(Box("4 2 1", "0 0 7.5", "0 1 0 1")));
  DrawFrame();
  ExpectColor(kGreen, 10, 30);
  ExpectColor(kBackground, 10, 34);
  ExpectColor(kBackground, 10, -22);
}

TEST_F(RobotModelPluginTest, DoesNotHideOthersWhileTransparent)
{
  canvas_->SetLean(0.0);
  OpenDisplay(RedRobot());
  Render25d(true);
  SetAlpha(0.0);
  const auto transparent = plugin_;
  OpenDisplay(Robot(Box("4 2 0.1", "0 0 0", "0 1 0 1")));
  Render25d(true);
  DrawFrame();
  ExpectColor(kGreen, -20, 5);
  canvas_->RemovePlugin(transparent);
}

TEST_F(RobotModelPluginTest, SwitchesBetween25dAndAbove)
{
  canvas_->SetLean(0.6);
  OpenDisplay(RedRobot());
  for (int i = 0; i < 3; i++) {
    Render25d(true);
    Settle();
    ExpectColor(kDarkRed, -20, -14);
    // 2.5D doesn't need it.
    EXPECT_EQ(QSize(0, 0), ImageSize());

    Render25d(false);
    Settle();
    ExpectColor(kRed, -20, -14);
    EXPECT_EQ(QSize(124, 62), ImageSize());
  }
}

TEST_F(RobotModelPluginTest, DrawsATallRobotWhoseFootIsOutOfView)
{
  // A pole 10 m high leans 20 m up the screen, and is turned on its side in its
  // own frame.
  canvas_->SetLean(2.0);
  OpenDisplay(Robot(Box("10 1 1", "5 0 0", "1 0 0 1")));
  Render25d(true);
  PlaceFrame("base_link", 0.0, -15.0, 0.0, -M_PI / 2.0);
  Settle();
  ExpectColor(kDarkRed, -10, 60);

  // The bottom of the view is 18 m above its foot.
  canvas_->SetOffsetY(-8.0f);
  DrawFrame();
  ExpectColor(kDarkRed, -10, -80);

  // Far away, there's nothing.
  canvas_->SetOffsetY(-60.0f);
  DrawFrame();
  ExpectColor(kBackground, -10, 0);
  EXPECT_EQ("OK", Status());
}

TEST_F(RobotModelPluginTest, WaitsForItsTransform)
{
  OpenDisplay();
  Load(RedRobot());
  for (const bool render_25d : {false, true}) {
    SCOPED_TRACE(render_25d);
    Render25d(render_25d);
    for (int i = 0; i < 50; i++) {
      DrawFrame();
      ExpectColor(kBackground, -20, 0);
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_EQ("No TF for \"base_link\"", Status());
  }
  PlaceFrame("base_link", 0.0, 0.0);
  for (const bool render_25d : {true, false}) {
    SCOPED_TRACE(render_25d);
    Render25d(render_25d);
    Settle();
    ExpectColor(kRed, -20, 0);
    EXPECT_EQ("OK", Status());
  }
}

TEST_F(RobotModelPluginTest, ClosesWhileItMakesTheImage)
{
  for (int i = 0; i < 10; i++) {
    OpenDisplay(TexturedRobot());
    DrawFrame();
    std::this_thread::sleep_for(std::chrono::milliseconds(i));
    CloseDisplay();
    ASSERT_EQ(textures_before_, Textures());
  }
}

TEST_F(RobotModelPluginTest, DrawsInANewWindow)
{
  // Floating the panel in rqt makes a new OpenGL context (#1336).
  OpenDisplay(TexturedRobot());
  for (const bool render_25d : {false, true}) {
    SCOPED_TRACE(render_25d);
    Render25d(render_25d);
    Settle();
    ExpectColor(kRed, -20, 20);

    QWidget window;
    auto * layout = new QVBoxLayout(&window);
    layout->setContentsMargins(0, 0, 0, 0);
    canvas_->setParent(&window);
    layout->addWidget(canvas_.get());
    window.resize(kWidth, kHeight);
    window.show();
    DrawFrame();
    Settle();
    ExpectColor(kRed, -20, 20);
    ExpectColor(kYellow, 20, -20);

    canvas_->setParent(nullptr);
    canvas_->show();
    DrawFrame();
    Settle();
    ExpectColor(kBlue, -20, -20);
  }
  CloseDisplay();
  // The new context has textures of its own from Qt.
  DrawFrames(5);
  textures_before_ = Textures();
  buffers_before_ = Buffers();
}

int main(int argc, char ** argv)
{
  const mapviz::test_support::VirtualDisplay display;
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_robot_model_drawing");

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
