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
#include <QDir>
#include <QFileInfo>
#include <QLineEdit>
#include <QString>
#include <QStringAlgorithms>
#include <QWidget>
#include <yaml-cpp/yaml.h>

#include <functional>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include <mapviz/settings_check.hpp>
#include <multires_image/multires_image_plugin.hpp>
#include <multires_image/multires_view.hpp>
#include <multires_image/tile_set.hpp>
#include "swri_transform_util/georeference.h"
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "tile_set_on_disk.hpp"

namespace mapviz_plugins
{
class MultiresImagePluginTest : public ::testing::Test
{
protected:
  /// Loads @p yaml, and returns the config that would be saved.
  YAML::Node SaveAfterLoading(const std::string & yaml)
  {
    plugin_.LoadConfigPlugin(YAML::Load(yaml), "");
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin_.SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return YAML::Load(emitter.c_str());
  }

  /// Places the tile set in the fixed frame.
  void SetTransform(const tf2::Transform & transform)
  {
    plugin_.transform_ = swri_transform_util::Transform(transform);
    plugin_.inverse_transform_ = swri_transform_util::Transform(transform.inverse());
  }

  bool IsOpen() const
  {
    return plugin_.loaded_ && plugin_.tile_set_ != nullptr && plugin_.tile_view_ != nullptr;
  }

  bool IsClosed() const
  {
    return !plugin_.loaded_ && plugin_.tile_set_ == nullptr && plugin_.tile_view_ == nullptr;
  }

  tf2::Vector3 ToTileSet(const tf2::Vector3 & point) const
  {
    return plugin_.ToTileSet(point.x(), point.y());
  }

  MultiresImagePlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::MultiresImagePluginTest;

TEST_F(MultiresImagePluginTest, FindsTheTilesDrawnAtAPosition)
{
  // The offset wasn't taken into account, so the detailed tiles were loaded
  // for another part of the image than the one in view (#1228).
  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, 0.5);
  const tf2::Transform transform(rotation, tf2::Vector3(100.0, -200.0, 0.0));
  SetTransform(transform);
  SaveAfterLoading("{offset_x: 3000, offset_y: -40}");

  const tf2::Vector3 in_image(12.0, 34.0, 0.0);
  const tf2::Vector3 drawn = transform * in_image + tf2::Vector3(3000.0, -40.0, 0.0);
  const tf2::Vector3 found = ToTileSet(drawn);
  EXPECT_NEAR(in_image.x(), found.x(), 1e-6);
  EXPECT_NEAR(in_image.y(), found.y(), 1e-6);
}

TEST(MultiresImageConfig, KeepsEveryControl)
{
  // #1379.
  const mapviz::SettingsCheck check = mapviz::CheckSettings(
    [] {return std::make_shared<mapviz_plugins::MultiresImagePlugin>();});
  for (const std::string & problem : check.problems) {
    ADD_FAILURE() << problem;
  }
  EXPECT_GT(check.settings, 0);
}

TEST_F(MultiresImagePluginTest, FindsAnImageAgainThatWasGivenByARelativePath)
{
  // The path is relative to where mapviz was started, but was saved as it is,
  // and then taken to be relative to the config file (#1379).
  const multires_image::test::TileSetOnDisk image(300, 300);
  const QFileInfo geo_file(QString::fromStdString(image.GeoFile()));
  const QString previous = QDir::currentPath();
  ASSERT_TRUE(QDir::setCurrent(geo_file.path()));
  auto * path = plugin_.GetConfigWidget(nullptr)->findChild<QLineEdit *>("path");
  path->setText(geo_file.fileName());
  path->editingFinished();
  EXPECT_TRUE(IsOpen());
  ASSERT_TRUE(QDir::setCurrent(previous));

  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin_.SaveConfigPlugin(emitter, "/settings/config");
  emitter << YAML::EndMap;
  plugin_.Shutdown();
  EXPECT_TRUE(IsClosed());
  plugin_.LoadConfigPlugin(YAML::Load(emitter.c_str()), "/settings/config");
  EXPECT_TRUE(IsOpen());
}

TEST_F(MultiresImagePluginTest, KeepsLargeOffsets)
{
  // They were limited to -100 to 99.99 when loaded (#1228).
  const YAML::Node saved = SaveAfterLoading("{offset_x: -2500.5, offset_y: 750000}");
  EXPECT_DOUBLE_EQ(-2500.5, saved["offset_x"].as<double>());
  EXPECT_DOUBLE_EQ(750000.0, saved["offset_y"].as<double>());
}

TEST_F(MultiresImagePluginTest, UsesTheOffsetsShown)
{
  // Too small to change what the widget shows, so it signals no change.
  EXPECT_DOUBLE_EQ(0.0, SaveAfterLoading("offset_x: 0.004")["offset_x"].as<double>());
}

TEST_F(MultiresImagePluginTest, ShutdownClosesTheImage)
{
  // Its textures were only freed when the display was destroyed, which is too
  // late to make the canvas's OpenGL context current (#1242).
  const multires_image::test::TileSetOnDisk image(300, 300);
  const std::string config = "path: " + image.GeoFile();
  SaveAfterLoading(config);
  EXPECT_TRUE(IsOpen());

  plugin_.Shutdown();
  EXPECT_TRUE(IsClosed());

  SaveAfterLoading(config);
  EXPECT_TRUE(IsOpen());
}

TEST_F(MultiresImagePluginTest, StaysOpenAfterReleasingItsTextures)
{
  // It kept using them in the canvas's next OpenGL context, which crashed
  // Mapviz (#1336).
  plugin_.ReleaseGl();
  EXPECT_TRUE(IsClosed());

  const multires_image::test::TileSetOnDisk image(300, 300);
  SaveAfterLoading("path: " + image.GeoFile());
  plugin_.ReleaseGl();
  EXPECT_TRUE(IsOpen());
}

TEST(MultiresView, PicksTheSameLayerHoweverTheImageIsRotated)
{
  // The pixels of rotated images seemed larger, so tiles with too much detail were
  // loaded (#1325).
  multires_image::test::WithPixelsOfOneMeter(
    [](const multires_image::test::TileSetOnDisk & on_disk, double meter) {
      multires_image::TileSet tiles(on_disk.GeoFile());
      ASSERT_TRUE(tiles.Load());
      mapviz_plugins::MultiresView view(&tiles, nullptr);
      double x, y;
      tiles.GeoReference().GetCoordinate(2048, 256, x, y);
      // Layer 2 has pixels of 4 m, and layer 3 of 8 m.  The scale is in meters.
      view.SetView(x, y, 100.0 * meter, 100.0 * meter, 6.0);
      EXPECT_EQ(2, view.Layer());
    });
}

int main(int argc, char ** argv)
{
  // The plugin builds a QWidget based config panel in its constructor, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
