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
#include <QByteArray>
#include <QObject>
#include <QSurfaceFormat>
#include <QtGlobal>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include <multires_image/QGLMap.hpp>
#include <multires_image/tile_cache.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_view.hpp>
#include <tf2/LinearMath/Vector3.hpp>

#include "swri_transform_util/georeference.h"
#include "tile_set_on_disk.hpp"

namespace multires_image
{
/// A map that shows a small tile set, or another one.
class QGLMapTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(tiles_.Load());
    ShowTiles();
  }

  void ShowTiles()
  {
    map_->SetTiles(&tiles_);
    QObject::connect(
      map_->m_tileView->Cache(), &QObject::destroyed, map_.get(), [this]() {++caches_deleted_;});
  }

  /// Shows a tile set in a view of 600 x 400 pixels.
  void Show(TileSet * tiles)
  {
    map_->SetTiles(tiles);
    map_->resize(600, 400);
    // This has no OpenGL context to initialize it with.
    map_->m_initialized = true;
    map_->UpdateView();
  }

  /// Zooms in so that the view is 60 x 40 units.
  void ZoomIn()
  {
    map_->m_fit_scene = false;
    map_->m_scale = 0.1;
    map_->UpdateView();
  }

  void MoveTo(const tf2::Vector3 & center) {map_->ChangeCenter(center.x(), center.y());}

  /// Whether a point is in view, or on its edge.
  bool InView(const tf2::Vector3 & point) const
  {
    const double margin = 0.01;
    return point.x() >= map_->m_view_top_left.x() - margin &&
           point.x() <= map_->m_view_bottom_right.x() + margin &&
           point.y() >= map_->m_view_bottom_right.y() - margin &&
           point.y() <= map_->m_view_top_left.y() + margin;
  }

  const test::TileSetOnDisk on_disk_{512, 512};
  TileSet tiles_{on_disk_.GeoFile()};
  std::unique_ptr<QGLMap> map_ = std::make_unique<QGLMap>();
  /// A tile cache waits for its threads when it is deleted.
  int caches_deleted_ = 0;
};
}  // namespace multires_image

using multires_image::QGLMapTest;
using multires_image::TileSet;
using multires_image::test::TileSetOnDisk;

namespace
{
double Clamp(double center, double view_size, double scene_edge1, double scene_edge2)
{
  return multires_image::QGLMap::ClampViewCenter(center, view_size, scene_edge1, scene_edge2);
}
}  // namespace

TEST(QGLMap, ZoomedInViewPansFreelyInsideTheScene)
{
  // A 10 unit view in a 100 unit scene can center anywhere from 5 to 95.
  // The vertical clamp used to re-center a view smaller than the scene, so it
  // couldn't pan up or down (#1012).
  EXPECT_DOUBLE_EQ(30.0, Clamp(30.0, 10.0, 0.0, 100.0));
  EXPECT_DOUBLE_EQ(5.0, Clamp(5.0, 10.0, 0.0, 100.0));
  EXPECT_DOUBLE_EQ(95.0, Clamp(95.0, 10.0, 0.0, 100.0));
}

TEST(QGLMap, ZoomedInViewStopsAtTheSceneEdges)
{
  EXPECT_DOUBLE_EQ(5.0, Clamp(-20.0, 10.0, 0.0, 100.0));
  EXPECT_DOUBLE_EQ(95.0, Clamp(140.0, 10.0, 0.0, 100.0));
}

TEST(QGLMap, ClampsTheSameWhicheverWayTheSceneRuns)
{
  // A north-up image's first row has the larger y, so the scene's top left is
  // above its bottom right.
  EXPECT_DOUBLE_EQ(30.0, Clamp(30.0, 10.0, 100.0, 0.0));
  EXPECT_DOUBLE_EQ(5.0, Clamp(-20.0, 10.0, 100.0, 0.0));
  EXPECT_DOUBLE_EQ(95.0, Clamp(140.0, 10.0, 100.0, 0.0));
}

TEST(QGLMap, ZoomedOutViewCentersOnTheScene)
{
  EXPECT_DOUBLE_EQ(50.0, Clamp(30.0, 200.0, 0.0, 100.0));
  EXPECT_DOUBLE_EQ(50.0, Clamp(30.0, 200.0, 100.0, 0.0));
  EXPECT_DOUBLE_EQ(50.0, Clamp(30.0, 100.0, 0.0, 100.0));
}

TEST(QGLMap, WorksAwayFromTheOrigin)
{
  // UTM coordinates, with a scene 2000 units tall.
  EXPECT_DOUBLE_EQ(3301000.0, Clamp(3301000.0, 500.0, 3302000.0, 3300000.0));
  EXPECT_DOUBLE_EQ(3301750.0, Clamp(3309000.0, 500.0, 3302000.0, 3300000.0));
}

TEST(QGLMap, FitsTheWholeSceneInTheView)
{
  // The viewer used to open at one unit per pixel, which for an image in
  // degrees was too small to see.
  EXPECT_DOUBLE_EQ(0.0001, multires_image::QGLMap::ScaleToFit(400, 300, 0.04, 0.01));
  EXPECT_DOUBLE_EQ(0.0002, multires_image::QGLMap::ScaleToFit(400, 300, 0.04, 0.06));
  EXPECT_DOUBLE_EQ(10.0, multires_image::QGLMap::ScaleToFit(400, 300, 4000, 3000));
}

TEST(QGLMap, FitsASceneInAViewWithoutASize)
{
  EXPECT_DOUBLE_EQ(5.0, multires_image::QGLMap::ScaleToFit(0, 0, 5, 3));
}

TEST(QGLMap, NarrowsDegreesOfLongitudeAwayFromTheEquator)
{
  // A degree used to be drawn the same size both ways, which stretched wgs84
  // images sideways.
  using multires_image::QGLMap;
  const std::string wgs84 = multires_image::TileSet::ProjectionFrame("geographic");
  EXPECT_DOUBLE_EQ(1.0, QGLMap::XUnitsPerYUnit(wgs84, 0.0));
  EXPECT_NEAR(1.148, QGLMap::XUnitsPerYUnit(wgs84, 29.45), 0.001);
  EXPECT_NEAR(2.0, QGLMap::XUnitsPerYUnit(wgs84, 60.0), 1e-9);
  EXPECT_NEAR(2.0, QGLMap::XUnitsPerYUnit(wgs84, -60.0), 1e-9);
  EXPECT_DOUBLE_EQ(100.0, QGLMap::XUnitsPerYUnit(wgs84, 90.0));
}

TEST(QGLMap, KeepsMetersTheSameBothWays)
{
  using multires_image::QGLMap;
  EXPECT_DOUBLE_EQ(
    1.0, QGLMap::XUnitsPerYUnit(multires_image::TileSet::ProjectionFrame("utm"), 3259000.0));
  EXPECT_DOUBLE_EQ(1.0, QGLMap::XUnitsPerYUnit("map", 60.0));
}

TEST_F(QGLMapTest, StopsLoadingTilesWhenDeleted)
{
  // The threads that load the tiles ran until the program exited (#1253).
  map_.reset();
  EXPECT_EQ(1, caches_deleted_);
}

TEST_F(QGLMapTest, StopsLoadingTilesThatAreRemovedOrReplaced)
{
  map_->RemoveTiles();
  EXPECT_EQ(1, caches_deleted_);
  // There is nothing to show now, or to remove.
  map_->UpdateView();
  map_->RemoveTiles();
  EXPECT_EQ(1, caches_deleted_);

  ShowTiles();
  ShowTiles();
  EXPECT_EQ(2, caches_deleted_);
}

TEST_F(QGLMapTest, ReachesTheCornersOfARotatedImage)
{
  // Only two opposite corners were used, so the view couldn't be moved to the
  // others, or fit them in (#1254).
  for (const double degrees : {0.0, 30.0, 45.0, 90.0, 135.0, 180.0, 300.0}) {
    SCOPED_TRACE(degrees);
    const TileSetOnDisk on_disk(1024, 512, 256, degrees * M_PI / 180.0);
    TileSet tiles(on_disk.GeoFile());
    ASSERT_TRUE(tiles.Load());
    std::vector<tf2::Vector3> corners;
    for (const int column : {0, 1024}) {
      for (const int row : {0, 512}) {
        double x, y;
        tiles.GeoReference().GetCoordinate(column, row, x, y);
        corners.emplace_back(x, y, 0.0);
      }
    }

    Show(&tiles);
    for (const tf2::Vector3 & corner : corners) {
      EXPECT_TRUE(InView(corner)) << corner.x() << ", " << corner.y();
    }

    ZoomIn();
    for (const tf2::Vector3 & corner : corners) {
      EXPECT_FALSE(InView(corner));
      MoveTo(corner);
      EXPECT_TRUE(InView(corner)) << corner.x() << ", " << corner.y();
    }

    // The view stops at the edges of the area that holds the image.
    MoveTo(tf2::Vector3(1e6, 1e6, 0.0));
    const tf2::Vector3 far = map_->ViewCenter();
    double x_max = corners[0].x();
    double y_max = corners[0].y();
    for (const tf2::Vector3 & corner : corners) {
      x_max = std::max(x_max, corner.x());
      y_max = std::max(y_max, corner.y());
    }
    EXPECT_NEAR(x_max - 30.0, far.x(), 0.01);
    EXPECT_NEAR(y_max - 20.0, far.y(), 0.01);
    map_->RemoveTiles();
  }
}

TEST(TileView, PicksTheSameLayerHoweverTheImageIsRotated)
{
  // The pixels of rotated images, and of wgs84 ones away from the equator, seemed
  // larger, so tiles with too much detail were loaded (#1325).
  multires_image::test::WithPixelsOfOneMeter(
    [](const TileSetOnDisk & on_disk, double meter) {
      TileSet tiles(on_disk.GeoFile());
      ASSERT_TRUE(tiles.Load());
      multires_image::TileView view(&tiles, nullptr);
      double x, y;
      tiles.GeoReference().GetCoordinate(2048, 256, x, y);
      // Layer 2 has pixels of 4 m, and layer 3 of 8 m.
      view.SetView(x, y, 100.0 * meter, 100.0 * meter, 6.0 * meter);
      EXPECT_EQ(2, view.Layer());
    });
}

TEST(QGLMap, UsesDesktopOpenGl)
{
  // On Wayland, it used OpenGL ES, which doesn't have the functions that draw
  // the tiles, so the map was blank.  Its window has to use desktop OpenGL too,
  // to share textures with it.
  const QSurfaceFormat original = QSurfaceFormat::defaultFormat();
  QSurfaceFormat::setDefaultFormat(QSurfaceFormat());

  const multires_image::QGLMap map;
  EXPECT_EQ(QSurfaceFormat::OpenGL, map.format().renderableType());
  EXPECT_EQ(QSurfaceFormat::CompatibilityProfile, map.format().profile());
  EXPECT_EQ(QSurfaceFormat::OpenGL, QSurfaceFormat::defaultFormat().renderableType());

  QSurfaceFormat::setDefaultFormat(original);
}

int main(int argc, char ** argv)
{
  // QOpenGLWidget needs a QApplication, which needs a display.
  if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
  }
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
