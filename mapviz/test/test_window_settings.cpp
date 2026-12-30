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
#include <QAction>
#include <QApplication>
#include <QDockWidget>
#include <QSize>
#include <QString>
#include <QTemporaryDir>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <initializer_list>
#include <string>

#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
/// Mapviz's window, which opens and saves configs given as YAML.  It is never
/// shown, so it doesn't start up fully, and needs no OpenGL context.
class Window : public mapviz::Mapviz
{
public:
  Window()
  : Mapviz(false, 0, nullptr) {}

  void OpenYaml(const std::string & yaml)
  {
    std::ofstream(Path()) << yaml;
    Open(Path());
  }

  YAML::Node SavedYaml()
  {
    Save(Path());
    return YAML::LoadFile(Path());
  }

  bool IsChecked(const QString & action) const {return findChild<QAction *>(action)->isChecked();}

  const mapviz::MapCanvas & Canvas() const {return *findChild<mapviz::MapCanvas *>();}
  const QDockWidget & Panel() const {return *findChild<QDockWidget *>(QString("configdock"));}

private:
  std::string Path() const {return folder_.filePath("config.mvc").toStdString();}

  QTemporaryDir folder_;
};
}  // namespace

TEST(WindowSettings, OpeningAConfigTurnsOffAFixedSize)
{
  // Nothing switched the window back to Resizable, and it couldn't take the
  // config's size (#1244).
  Window window;
  for (const std::string size : {"720p", "480p"}) {
    SCOPED_TRACE(size);
    window.OpenYaml("force_" + size + ": true");
    EXPECT_TRUE(window.IsChecked(QString::fromStdString("actionForce_" + size)));
    EXPECT_EQ(window.Canvas().minimumSize(), window.Canvas().maximumSize());

    window.OpenYaml("{window_width: 640, window_height: 560}");
    EXPECT_TRUE(window.IsChecked("actionResizable"));
    EXPECT_LT(window.Canvas().minimumWidth(), window.Canvas().maximumWidth());
    EXPECT_EQ(640, window.width());
    EXPECT_EQ(560, window.height());
    EXPECT_FALSE(window.SavedYaml()["force_" + size]);
  }
}

TEST(WindowSettings, OpeningAConfigSwitchesBetweenFixedSizes)
{
  Window window;
  window.OpenYaml("force_720p: true");
  window.OpenYaml("force_480p: true");
  EXPECT_FALSE(window.IsChecked("actionForce_720p"));
  EXPECT_TRUE(window.IsChecked("actionForce_480p"));
  EXPECT_EQ(QSize(640, 480), window.Canvas().maximumSize());
}

TEST(WindowSettings, ViewScaleLimitsReplaceTheOldOnes)
{
  Window window;
  window.OpenYaml("{min_view_scale: 1.0, max_view_scale: 10.0, view_scale: 5.0}");
  EXPECT_FLOAT_EQ(5.0f, window.Canvas().ViewScale());

  // The new minimum is above the old maximum, which limited it (#1244).
  window.OpenYaml("{min_view_scale: 20.0, max_view_scale: 30.0, view_scale: 25.0}");
  EXPECT_FLOAT_EQ(20.0f, window.Canvas().MinViewScale());
  EXPECT_FLOAT_EQ(30.0f, window.Canvas().MaxViewScale());
  EXPECT_FLOAT_EQ(25.0f, window.Canvas().ViewScale());

  // And the other way around.
  window.OpenYaml("{min_view_scale: 1.0, max_view_scale: 10.0, view_scale: 5.0}");
  EXPECT_FLOAT_EQ(1.0f, window.Canvas().MinViewScale());
  EXPECT_FLOAT_EQ(10.0f, window.Canvas().MaxViewScale());
  EXPECT_FLOAT_EQ(5.0f, window.Canvas().ViewScale());

  // Either one can be left out.
  window.OpenYaml("max_view_scale: 8.0");
  EXPECT_FLOAT_EQ(1.0f, window.Canvas().MinViewScale());
  EXPECT_FLOAT_EQ(8.0f, window.Canvas().MaxViewScale());
}

TEST(WindowSettings, SavesThePanelWidthWhileItIsUnpinned)
{
  // The width of the collapsed panel was saved instead, and ignored when the
  // config was opened (#1244).
  Window window;
  window.OpenYaml("panel_width: 500");
  EXPECT_EQ(500, window.SavedYaml()["panel_width"].as<int>());
  window.TogglePinConfigPanel(false);
  EXPECT_EQ(500, window.SavedYaml()["panel_width"].as<int>());

  // Opening a config leaves it collapsed, but it opens to the new width.
  const int collapsed = window.Panel().maximumWidth();
  EXPECT_LT(collapsed, 100);
  window.OpenYaml("panel_width: 600");
  EXPECT_EQ(collapsed, window.Panel().maximumWidth());
  EXPECT_LE(window.Panel().minimumWidth(), collapsed);
  EXPECT_EQ(600, window.SavedYaml()["panel_width"].as<int>());
}

int main(int argc, char ** argv)
{
  // The test runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
