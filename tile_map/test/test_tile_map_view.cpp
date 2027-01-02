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
#include <QString>
#include <QTemporaryDir>
#include <QtGlobal>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform.h"
#include "swri_transform_util/wgs84_transformer.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tile_map/carto_source.hpp>
#include <tile_map/terrain.hpp>
#include <tile_map/tile_map_view.hpp>
#include <tile_map/wmts_source.hpp>

namespace
{
/// The tile map plugin always looks up the transform from the local XY origin
/// frame to the target frame. When the target frame *is* the local XY frame
/// -- the usual case, and what the mapviz "map" fixed frame gives you -- that
/// lookup returns the identity.
geometry_msgs::msg::TransformStamped IdentityTf()
{
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "map";
  tf.child_frame_id = "map";
  tf.transform.rotation.w = 1.0;
  return tf;
}

using LocalXyPtr = std::shared_ptr<swri_transform_util::LocalXyWgs84Util>;

swri_transform_util::Transform Wgs84ToLocalXy(const LocalXyPtr & local_xy)
{
  return swri_transform_util::Transform(
    std::make_shared<swri_transform_util::Wgs84ToTfTransform>(IdentityTf(), local_xy));
}

/// A point roughly 250 m north east of the given origin, expressed the way
/// TileMapView::InitializeTile() expresses tile corners: x is longitude in
/// degrees, y is latitude in degrees.
tf2::Vector3 TileCornerNearOrigin(double latitude, double longitude)
{
  return tf2::Vector3(longitude + 0.002246, latitude + 0.002246, 0.0);
}
}  // namespace

namespace tile_map
{
/// TileMapView grants this fixture friendship. Its transform belongs to the
/// render thread and has no accessor, so reaching it from a test means going
/// through here; gtest bodies derive from the fixture and can call these
/// helpers, but get no access to TileMapView themselves.
class TileMapViewTest : public testing::Test
{
protected:
  static tf2::Vector3 ApplyAppliedTransform(const TileMapView & view, const tf2::Vector3 & point)
  {
    return view.transform_ * point;
  }

  /// The URL of every tile the view has made, including the precache.
  static std::vector<QString> TileUrls(const TileMapView & view)
  {
    std::vector<QString> urls;
    for (const Tile & tile : view.tiles_) {
      urls.push_back(tile.url);
    }
    for (const Tile & tile : view.precache_) {
      urls.push_back(tile.url);
    }
    return urls;
  }

  /// The columns of the tiles in the first row, from the west.
  static std::vector<int64_t> Columns(const TileMapView & view)
  {
    std::vector<int64_t> columns;
    for (const Tile & tile : view.tiles_) {
      if (tile.y == view.tiles_.front().y) {
        columns.push_back(tile.x);
      }
    }
    return columns;
  }

  static Tile InitializeTile(TileMapView & view, int32_t level, int64_t x, int64_t y)
  {
    Tile tile;
    view.InitializeTile(level, x, y, tile, 0);
    return tile;
  }

  /// Assert that the view is projecting tile corners the way the transform it
  /// was handed says it should, rather than leaving them in degrees.
  static void ExpectProjectsLikeLocalXy(
    const TileMapView & view,
    const LocalXyPtr & local_xy,
    const tf2::Vector3 & corner)
  {
    double expected_x, expected_y;
    ASSERT_TRUE(local_xy->ToLocalXy(corner.y(), corner.x(), expected_x, expected_y));

    const tf2::Vector3 transformed = ApplyAppliedTransform(view, corner);

    EXPECT_NEAR(expected_x, transformed.x(), 1e-6);
    EXPECT_NEAR(expected_y, transformed.y(), 1e-6);
  }
};

}  // namespace tile_map

// cppcheck cannot parse TEST_F() inside a namespace.
using tile_map::TileMapView;
using tile_map::TileMapViewTest;

/// Regression test for https://github.com/swri-robotics/mapviz/issues/909.
///
/// A WGS84 transform whose local origin is at lat/lon (0, 0) -- what a Gazebo
/// simulation typically publishes -- has the same origin and orientation as
/// the identity transform, because transforming (0, 0, 0) lands on the origin
/// itself. SetTransform() used to compare only those two properties and so
/// discarded the transform, leaving the tiles in degrees. A tileset covering
/// 500 m was drawn 4.5 mm across.
TEST_F(TileMapViewTest, AppliesWgs84TransformWithOriginAtLatLonZero)
{
  TileMapView view;

  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(0.0, 0.0);
  view.SetTransform(Wgs84ToLocalXy(local_xy));

  const tf2::Vector3 corner = TileCornerNearOrigin(0.0, 0.0);
  ExpectProjectsLikeLocalXy(view, local_xy, corner);

  // Guard against the degenerate failure explicitly: the corner has to come
  // out in meters, not left behind as 0.002246 degrees.
  const tf2::Vector3 transformed = ApplyAppliedTransform(view, corner);
  EXPECT_GT(std::abs(transformed.x()), 200.0);
  EXPECT_GT(std::abs(transformed.y()), 200.0);
}

/// The case that always worked: with a real-world origin, transforming
/// (0, 0, 0) lands millions of meters away from the local origin, so the old
/// comparison happened to notice the difference.
TEST_F(TileMapViewTest, AppliesWgs84TransformWithNonZeroOrigin)
{
  TileMapView view;

  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);
  view.SetTransform(Wgs84ToLocalXy(local_xy));

  ExpectProjectsLikeLocalXy(view, local_xy, TileCornerNearOrigin(29.45, -98.6));
}

/// Setting an equivalent transform a second time is a no-op, but it must not
/// leave a stale or partially applied transform behind. SetTransform() is
/// called once per frame, so this is the common path.
TEST_F(TileMapViewTest, KeepsTransformWhenSetAgainWithAnEquivalentTransform)
{
  TileMapView view;

  auto local_xy = std::make_shared<swri_transform_util::LocalXyWgs84Util>(0.0, 0.0);
  view.SetTransform(Wgs84ToLocalXy(local_xy));
  view.SetTransform(Wgs84ToLocalXy(local_xy));

  ExpectProjectsLikeLocalXy(view, local_xy, TileCornerNearOrigin(0.0, 0.0));
}

/// The skip must not become "only ever apply the first transform": when the
/// local XY origin moves, the tiles have to be re-projected around the new one.
TEST_F(TileMapViewTest, AppliesUpdatedTransformWhenLocalOriginChanges)
{
  TileMapView view;

  auto null_island = std::make_shared<swri_transform_util::LocalXyWgs84Util>(0.0, 0.0);
  view.SetTransform(Wgs84ToLocalXy(null_island));

  auto san_antonio = std::make_shared<swri_transform_util::LocalXyWgs84Util>(29.45, -98.6);
  view.SetTransform(Wgs84ToLocalXy(san_antonio));

  ExpectProjectsLikeLocalXy(view, san_antonio, TileCornerNearOrigin(29.45, -98.6));
}

TEST_F(TileMapViewTest, SubdividedTileCoversExactlyOneTile)
{
  TileMapView view;
  // Never fetched: the test only looks at the geometry.
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));

  for (int32_t level = 0; level <= 20; level++) {
    SCOPED_TRACE("level " + std::to_string(level));
    const int64_t n = int64_t{1} << level;
    const int64_t x = n / 3;
    const int64_t y = n / 3;
    const tile_map::Tile tile = InitializeTile(view, level, x, y);

    // DrawTiles() steps texture coordinates by subwidth across subdiv_count
    // quads, so the product has to be exactly one for u and v to end at 1.0
    // rather than repeating the texture past the tile's edge (#911).
    ASSERT_GE(tile.subdiv_count, 1);
    EXPECT_DOUBLE_EQ(1.0, tile.subdiv_count * tile.subwidth);

    const size_t side = static_cast<size_t>(tile.subdiv_count) + 1;
    ASSERT_EQ(side * side, tile.points.size());

    // The grid's corners are the tile's own corners, from the Web Mercator
    // tile formulas.
    const auto longitude = [n](double tile_x) {return tile_x / n * 360.0 - 180.0;};
    const auto latitude = [n](double tile_y) {
        return std::atan(std::sinh(M_PI * (1.0 - 2.0 * tile_y / n))) * 180.0 / M_PI;
      };
    EXPECT_NEAR(longitude(x), tile.points.front().x(), 1e-9);
    EXPECT_NEAR(latitude(y), tile.points.front().y(), 1e-9);
    EXPECT_NEAR(longitude(x + 1), tile.points.back().x(), 1e-9);
    EXPECT_NEAR(latitude(y + 1), tile.points.back().y(), 1e-9);
  }
}

TEST_F(TileMapViewTest, ShowsTheEdgeOfTheMapPastIt)
{
  // The latitude was only limited to the poles, where the projection reaches
  // infinity, and that was converted to an integer (#1250).
  TileMapView view;
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  for (const double scale : {0.5, 1000.0}) {
    for (const double latitude : {-86.0, -90.0, -120.0, 86.0, 90.0, 120.0}) {
      SCOPED_TRACE(testing::Message() << latitude << " degrees, " << scale << " m per pixel");
      int32_t edge_level = -1;
      int32_t level = -1;
      int64_t x = -1;
      int64_t y = -1;
      view.SetView(std::copysign(85.0511, latitude), 10.0, scale, 800, 600);
      ASSERT_TRUE(view.GetCenterTile(edge_level, x, y));
      view.SetView(latitude, 10.0, scale, 800, 600);
      ASSERT_TRUE(view.GetCenterTile(level, x, y));
      EXPECT_EQ(edge_level, level);
      const int64_t rows = int64_t{1} << level;
      // The southern limit is up to a tile short of the edge when zoomed in.
      EXPECT_GE(y, latitude > 0.0 ? 0 : rows - 2);
      EXPECT_LE(y, latitude > 0.0 ? 1 : rows - 1);
      EXPECT_FALSE(TileUrls(view).empty());
    }
  }
}

TEST_F(TileMapViewTest, ContinuesAcross180Degrees)
{
  // Only the center's side of the line had tiles (#1308).
  TileMapView view;
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  for (const double longitude : {180.0, -180.0}) {
    SCOPED_TRACE(longitude);
    view.SetView(-17.0, longitude, 10.0, 800, 600);
    int32_t level = -1;
    int64_t x = -1;
    int64_t y = -1;
    ASSERT_TRUE(view.GetCenterTile(level, x, y));
    // As many columns on either side of the center's, without a gap.
    const std::vector<int64_t> columns = Columns(view);
    ASSERT_GE(columns.size(), 3u);
    const int64_t before = static_cast<int64_t>(columns.size()) / 2;
    for (size_t i = 0; i < columns.size(); i++) {
      EXPECT_EQ(
        tile_map::WrapColumn(level, x - before + static_cast<int64_t>(i)), columns[i]);
    }
  }

  // With the whole world in view, no column is there twice.
  view.SetView(0.0, 170.0, 1e5, 800, 600);
  int32_t level = -1;
  int64_t x = -1;
  int64_t y = -1;
  ASSERT_TRUE(view.GetCenterTile(level, x, y));
  const std::vector<int64_t> columns = Columns(view);
  ASSERT_EQ(size_t{1} << level, columns.size());
  for (size_t i = 0; i < columns.size(); i++) {
    EXPECT_EQ(static_cast<int64_t>(i), columns[i]);
  }
}

TEST_F(TileMapViewTest, IgnoresAViewThatIsNotFinite)
{
  TileMapView view;
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  view.SetView(29.45, -98.61, 0.5, 800, 600);
  const uint64_t revision = view.TextureRevision();

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  view.SetView(nan, -98.61, 0.5, 800, 600);
  view.SetView(infinity, -98.61, 0.5, 800, 600);
  view.SetView(29.45, nan, 0.5, 800, 600);
  view.SetView(29.45, -98.61, nan, 800, 600);
  view.SetView(29.45, -98.61, 0.0, 800, 600);
  EXPECT_EQ(revision, view.TextureRevision());
}

TEST_F(TileMapViewTest, ReportsWhenItsTexturesMayHaveChanged)
{
  // 2.5D rendering records these textures in a display list, so anything
  // that can change or free them has to change the revision.
  TileMapView view;
  uint64_t revision = view.TextureRevision();

  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  EXPECT_NE(revision, view.TextureRevision());
  revision = view.TextureRevision();

  view.SetView(29.45, -98.61, 0.5, 800, 600);
  EXPECT_NE(revision, view.TextureRevision());
  revision = view.TextureRevision();

  // The same view again leaves the tiles alone.
  view.SetView(29.45, -98.61, 0.5, 800, 600);
  EXPECT_EQ(revision, view.TextureRevision());

  view.RefreshTextures();
  EXPECT_NE(revision, view.TextureRevision());
  revision = view.TextureRevision();

  view.ResetCache();
  EXPECT_NE(revision, view.TextureRevision());

  // Nothing has loaded, so nothing is drawn with a texture yet.
  EXPECT_TRUE(view.DrawnTiles().empty());
}

TEST_F(TileMapViewTest, ResettingTheCacheRemakesTheTilesInView)
{
  // They kept their textures until the view moved to other tiles, which put
  // those back into the cache.
  TileMapView view;
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  view.SetView(29.45, -98.61, 0.5, 800, 600);
  const auto urls = TileUrls(view);
  ASSERT_FALSE(urls.empty());

  view.ResetCache();
  EXPECT_TRUE(TileUrls(view).empty());

  // The same view as before.
  view.SetView(29.45, -98.61, 0.5, 800, 600);
  EXPECT_EQ(urls, TileUrls(view));
}

TEST_F(TileMapViewTest, RemakesTilesWithANewApiKey)
{
  // Tiles used to keep the URL with the old key until the view moved to
  // other tiles, so the ones on screen kept failing (#1008).
  TileMapView view;
  auto source = std::make_shared<tile_map::CartoSource>(
    "carto", "file:///nonexistent/{level}/{x}/{y}.png", false, 19);
  source->SetApiKey("old-key");
  view.SetTileSource(source);
  view.SetView(29.45, -98.61, 0.5, 800, 600);
  ASSERT_FALSE(TileUrls(view).empty());
  EXPECT_FALSE(view.TilesAreStale());

  source->SetApiKey("new-key");
  EXPECT_TRUE(view.TilesAreStale());
  const uint64_t revision = view.TextureRevision();

  // The same view as before.
  view.SetView(29.45, -98.61, 0.5, 800, 600);

  EXPECT_FALSE(view.TilesAreStale());
  EXPECT_NE(revision, view.TextureRevision());
  const std::vector<QString> urls = TileUrls(view);
  ASSERT_FALSE(urls.empty());
  for (const QString & url : urls) {
    EXPECT_TRUE(url.endsWith("?key=new-key")) << url.toStdString();
  }
}

TEST_F(TileMapViewTest, TilesKnowWhereTheyAre)
{
  TileMapView view;
  view.SetTileSource(
    std::make_shared<tile_map::WmtsSource>(
      "test", "file:///nonexistent/{level}/{x}/{y}.png", true, 20));
  const tile_map::Tile tile = InitializeTile(view, 17, 29622, 54308);
  EXPECT_EQ(17, tile.level);
  EXPECT_EQ(29622, tile.x);
  EXPECT_EQ(54308, tile.y);
}

int main(int argc, char ** argv)
{
  // Resetting the cache mustn't delete the user's tiles.
  QTemporaryDir scratch;
  qputenv("XDG_CACHE_HOME", scratch.path().toLocal8Bit());
  // TileMapView owns an ImageCache, which needs a Qt event loop to live in.
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
