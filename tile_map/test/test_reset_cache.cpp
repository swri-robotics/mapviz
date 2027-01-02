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
#include <QByteArray>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QIODevice>
#include <QImage>
#include <QObject>
#include <QRgb>
#include <QString>
#include <QTemporaryDir>
#include <QtGlobal>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tile_map/building_layer.hpp>
#include <tile_map/contour_layer.hpp>
#include <tile_map/image_cache.hpp>
#include <tile_map/scene_25d.hpp>
#include <tile_map/stadia_source.hpp>
#include <tile_map/terrain.hpp>
#include <tile_map/tree_layer.hpp>
#include <tile_map/wmts_source.hpp>
#include "test_server.hpp"  // NOLINT(build/include_subdir)

using tile_map::BuildingLayer;
using tile_map::ContourLayer;
using tile_map::TreeLayer;

namespace
{
constexpr double LATITUDE = 29.45;
constexpr double LONGITUDE = -98.61;
/// An Overpass server's response with one building at about that place.
const char ONE_BUILDING[] =
  R"({"elements": [
    {"type": "way", "id": 11, "tags": {"building": "yes"}, "geometry": [
      {"lat": 29.4500, "lon": -98.6100}, {"lat": 29.4500, "lon": -98.6099},
      {"lat": 29.4501, "lon": -98.6099}, {"lat": 29.4500, "lon": -98.6100}]}]})";

void WriteFile(const QString & path, const QByteArray & data)
{
  QDir().mkpath(QFileInfo(path).absolutePath());
  QFile file(path);
  ASSERT_TRUE(file.open(QIODevice::WriteOnly));
  file.write(data);
}

size_t CountTrees(TreeLayer & trees)
{
  trees.Update();
  std::vector<const tile_map::ProjectedCrown *> crowns;
  trees.Collect(&crowns);
  return crowns.size();
}

size_t CountBuildings(const BuildingLayer & layer)
{
  std::vector<const tile_map::ProjectedBuilding *> buildings;
  layer.Collect(&buildings, nullptr);
  return buildings.size();
}
}  // namespace

namespace tile_map
{
class ContourLayerTest : public ::testing::Test
{
protected:
  /// Stands in for a tile that the image cache gave up on.
  void FailATile() {layer_.heights_[{12, 926, 1697}] = nullptr;}
  bool HasTiles() const {return !layer_.heights_.empty();}
  uint64_t Revision() const {return layer_.revision_;}

  ContourLayer layer_;
};

class BuildingLayerTest : public ::testing::Test
{
protected:
  static void SetRetryDelay(BuildingLayer & layer, qint64 delay_ms)
  {
    layer.failed_retry_ms_ = delay_ms;
  }
  static void SetBusyRetryDelay(BuildingLayer & layer, qint64 delay_ms)
  {
    layer.busy_retry_ms_ = delay_ms;
  }
  static void SetRequestTimeout(BuildingLayer & layer, int timeout_ms)
  {
    layer.request_timeout_ms_ = timeout_ms;
  }

  /// Shows the area with ONE_BUILDING once, and then only draws it, until that
  /// building has loaded.
  static ::testing::AssertionResult Loads(BuildingLayer & layer)
  {
    layer.SetView(LATITUDE, LONGITUDE, 0.1, 100, 100);
    const bool loaded = WaitFor(
      [&layer]() {
        layer.RetryFailed();
        return CountBuildings(layer) == 1;
      });
    bool is_error = false;
    const QString status = layer.Status(is_error);
    if (!loaded || is_error) {
      return ::testing::AssertionFailure() << "The status is: " << status.toStdString();
    }
    return ::testing::AssertionSuccess();
  }
};
}  // namespace tile_map

using tile_map::BuildingLayerTest;
using tile_map::ContourLayerTest;

TEST(TreeLayerReset, LooksAgainAtTilesThatFailed)
{
  // It remembered them as having no trees, whatever was reset (#1246).
  const QTemporaryDir folder;
  const auto source = std::make_shared<tile_map::WmtsSource>(
    "test", "file://" + folder.path() + "/{level}/{x}/{y}.png", true,
    TreeLayer::MAX_ANALYSIS_LEVEL);
  const QTemporaryDir cache_dir;
  const auto cache = std::make_shared<tile_map::ImageCache>(cache_dir.path());
  TreeLayer trees;
  ASSERT_TRUE(trees.SetImagery(source, cache));
  trees.SetView(LATITUDE, LONGITUDE, 1.0, 100, 100);

  // The cache gives up on a tile once it has failed a few times.
  const int32_t level = TreeLayer::AnalysisLevel(*source);
  const auto tiles =
    tile_map::TilesAround(level, LATITUDE, LONGITUDE, 0.5 * std::hypot(100, 100), 64);
  ASSERT_FALSE(tiles.empty());
  ASSERT_TRUE(
    WaitFor(
      [&]() {
        EXPECT_EQ(0u, CountTrees(trees));
        for (const auto & [x, y] : tiles) {
          if (cache->GetImage(
            source->GenerateTileHash(level, x, y), source->GenerateTileUrl(level, x, y)))
          {
            return false;
          }
        }
        return true;
      }));
  EXPECT_EQ(0u, CountTrees(trees));

  QImage canopy(256, 256, QImage::Format_RGB32);
  canopy.fill(qRgb(60, 90, 50));
  for (const auto & [x, y] : tiles) {
    const QString path = folder.path() + QString("/%1/%2/%3.png").arg(level).arg(x).arg(y);
    QDir().mkpath(QFileInfo(path).absolutePath());
    ASSERT_TRUE(canopy.save(path));
  }
  cache->Clear();
  EXPECT_EQ(0u, CountTrees(trees));
  trees.Reset();
  EXPECT_TRUE(WaitFor([&]() {return CountTrees(trees) > 0;}));
}

TEST(TreeLayerReset, StartsOverWhenTheSourcesTilesChange)
{
  // A new API key is set on the same source, so this went unnoticed (#1246).
  const auto source = std::make_shared<tile_map::StadiaSource>(
    "test", "https://example.com/{level}/{x}/{y}.png?api_key={api_key}", false, 18);
  const QTemporaryDir cache_dir;
  const auto cache = std::make_shared<tile_map::ImageCache>(cache_dir.path());
  TreeLayer trees;
  EXPECT_TRUE(trees.SetImagery(source, cache));
  EXPECT_FALSE(trees.SetImagery(source, cache));

  const uint64_t revision = trees.Revision();
  source->SetApiKey("key");
  EXPECT_TRUE(trees.SetImagery(source, cache));
  EXPECT_NE(revision, trees.Revision());
  EXPECT_FALSE(trees.SetImagery(source, cache));
}

TEST_F(ContourLayerTest, ResetForgetsTilesThatFailed)
{
  FailATile();
  ASSERT_TRUE(HasTiles());
  const uint64_t revision = Revision();
  layer_.Reset();
  EXPECT_FALSE(HasTiles());
  EXPECT_NE(revision, Revision());
}

TEST(BuildingLayerReset, DownloadsTheViewAgain)
{
  const QTemporaryDir folder;
  const QString response = folder.path() + "/response.json";
  const QByteArray no_buildings = R"({"elements": []})";

  // A file stands in for the server.  It isn't there yet.
  BuildingLayer layer(rclcpp::get_logger("test"), folder.path() + "/cache");
  layer.SetOverpassUrl("file://" + response);
  const auto set_view = [&layer]() {layer.SetView(LATITUDE, LONGITUDE, 0.1, 100, 100);};
  const auto status = [&layer]() {
      bool is_error = false;
      return layer.Status(is_error);
    };
  set_view();
  ASSERT_TRUE(WaitFor([&]() {return status() == "Couldn't reach the building data server";}))
    << status().toStdString();

  // It waits minutes before it tries again, unless it is reset.
  WriteFile(response, ONE_BUILDING);
  set_view();
  EXPECT_EQ(0u, CountBuildings(layer));
  layer.Reset();
  set_view();
  EXPECT_TRUE(WaitFor([&]() {return CountBuildings(layer) == 1;})) << status().toStdString();

  // What was downloaded is downloaded again too, instead of read from disk.
  WriteFile(response, no_buildings);
  layer.Reset();
  EXPECT_EQ(0u, CountBuildings(layer));
  EXPECT_TRUE(QDir(folder.path() + "/cache").isEmpty());
  set_view();
  ASSERT_TRUE(WaitFor([&]() {return !QDir(folder.path() + "/cache").isEmpty();}));
  EXPECT_EQ(0u, CountBuildings(layer));
}

TEST_F(BuildingLayerTest, RetriesWhileTheViewStaysStill)
{
  // It was only tried again when the view changed (#1364).
  const QTemporaryDir folder;
  const QString response = folder.path() + "/response.json";
  BuildingLayer layer(rclcpp::get_logger("test"), folder.path() + "/cache");
  layer.SetOverpassUrl("file://" + response);
  int failures = 0;
  QObject::connect(&layer, &BuildingLayer::RequestFailed, &layer, [&failures]() {failures++;});
  layer.SetView(LATITUDE, LONGITUDE, 0.1, 100, 100);
  ASSERT_TRUE(WaitFor([&]() {return failures == 1;}));

  // Not before the time is up, though.
  for (int i = 0; i < 20; i++) {
    layer.RetryFailed();
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(1, failures);

  SetRetryDelay(layer, 20);
  layer.Reset();
  layer.SetView(LATITUDE, LONGITUDE, 0.1, 100, 100);
  ASSERT_TRUE(
    WaitFor(
      [&]() {
        layer.RetryFailed();
        return failures >= 4;
      }));
  WriteFile(response, ONE_BUILDING);
  EXPECT_TRUE(
    WaitFor(
      [&]() {
        layer.RetryFailed();
        return CountBuildings(layer) == 1;
      }));
}

TEST_F(BuildingLayerTest, LoadsOnceABusyServerRecovers)
{
  for (const Answer answer : {Answer::Busy, Answer::TooManyRequests}) {
    SCOPED_TRACE(static_cast<int>(answer));
    TestServer server;
    server.Serve("/api", ONE_BUILDING);
    server.AnswerNext(5, answer);
    const QTemporaryDir folder;
    BuildingLayer layer(rclcpp::get_logger("test"), folder.path());
    layer.SetOverpassUrl(server.Url("/api"));
    // A busy server is asked again sooner than one with another problem.
    SetRetryDelay(layer, 60 * 60 * 1000);
    SetBusyRetryDelay(layer, 20);
    std::vector<std::string> errors;
    QObject::connect(
      &layer, &BuildingLayer::RequestFailed, &layer,
      [&errors](const QString &, const QString & error) {errors.push_back(error.toStdString());});

    EXPECT_TRUE(Loads(layer));
    EXPECT_EQ(6, server.Requests());
    EXPECT_EQ(
      std::vector<std::string>(5, "The building data server is busy; trying again in a minute"),
      errors);
  }
}

TEST_F(BuildingLayerTest, LoadsAfterAnswersThatAreCutShortOrNeverCome)
{
  // Overpass gets one request at a time, so one that is never answered holds up
  // the others.
  for (const Answer answer : {
    Answer::CutShort, Answer::CutShortWithoutLength, Answer::Stall, Answer::StallPartway})
  {
    SCOPED_TRACE(static_cast<int>(answer));
    TestServer server;
    server.Serve("/api", ONE_BUILDING);
    server.AnswerNext(3, answer);
    const QTemporaryDir folder;
    BuildingLayer layer(rclcpp::get_logger("test"), folder.path());
    layer.SetOverpassUrl(server.Url("/api"));
    SetRequestTimeout(layer, 100);
    SetRetryDelay(layer, 20);
    EXPECT_TRUE(Loads(layer));
    EXPECT_EQ(4, server.Requests());

    // What was cut short isn't kept on disk.
    BuildingLayer restarted(rclcpp::get_logger("test"), folder.path());
    restarted.SetOverpassUrl(server.Url("/api"));
    EXPECT_TRUE(Loads(restarted));
    EXPECT_EQ(4, server.Requests());
  }
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
