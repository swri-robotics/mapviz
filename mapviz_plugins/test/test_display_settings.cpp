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
#include <QOpenGLWidget>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/settings_check.hpp>

namespace
{
rclcpp::Node::SharedPtr g_node;

/// Stands in for the map canvas, which some displays repaint when a setting
/// changes.  It is never shown, so no OpenGL context is needed.
std::unique_ptr<QOpenGLWidget> g_canvas;

/// Every display in this package's library, so none has to be listed here.
class_loader::ClassLoader & Displays()
{
  static auto * loader = new class_loader::ClassLoader(MAPVIZ_PLUGINS_LIBRARY);
  return *loader;
}

std::vector<std::string> DisplayTypes()
{
  return Displays().getAvailableClasses<mapviz::MapvizPlugin>();
}

/// Mapviz provides the canvas through Initialize(), which also needs an OpenGL
/// context, so hand it over directly.
struct CanvasAccess : public mapviz::MapvizPlugin
{
  static void Set(mapviz::MapvizPlugin & plugin)
  {
    plugin.*(&CanvasAccess::canvas_) = g_canvas.get();
  }
};

std::shared_ptr<mapviz::MapvizPlugin> Create(const std::string & type)
{
  std::shared_ptr<mapviz::MapvizPlugin> plugin =
    Displays().createInstance<mapviz::MapvizPlugin>(type);
  plugin->SetNode(*g_node);
  CanvasAccess::Set(*plugin);
  return plugin;
}
}  // namespace

class DisplaySettings : public ::testing::TestWithParam<std::string> {};

TEST_P(DisplaySettings, ComeBackWhenTheyAreSavedAndLoaded)
{
  // Settings were often left out of SaveConfig() or LoadConfig(), and so reset
  // whenever mapviz started (#1379).
  const mapviz::SettingsCheck check = mapviz::CheckSettings([] {return Create(GetParam());});
  for (const std::string & problem : check.problems) {
    ADD_FAILURE() << problem;
  }
  // Move Base only has buttons.
  if (GetParam() != "mapviz_plugins::MoveBasePlugin") {
    EXPECT_GT(check.settings, 0);
  }
}

INSTANTIATE_TEST_SUITE_P(
  Displays, DisplaySettings, ::testing::ValuesIn(DisplayTypes()),
  [](const ::testing::TestParamInfo<std::string> & info) {
    return info.param.substr(info.param.rfind(':') + 1);
  });

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_display_settings");
  g_canvas = std::make_unique<QOpenGLWidget>();

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  g_canvas.reset();
  g_node.reset();
  rclcpp::shutdown();
  return result;
}
