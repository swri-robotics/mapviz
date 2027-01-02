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
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QPointF>
#include <QString>

#include <initializer_list>
#include <memory>
#include <string>
#include <utility>

#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>

#include "tile_set_on_disk.hpp"

namespace
{
using multires_image::test::TileSetOnDisk;

std::unique_ptr<multires_image::TileSet> Load(const TileSetOnDisk & on_disk, bool & loaded)
{
  auto tile_set = std::make_unique<multires_image::TileSet>(on_disk.GeoFile());
  loaded = tile_set->Load();
  return tile_set;
}
}  // namespace

TEST(TileSet, LoadsEveryLayer)
{
  const TileSetOnDisk on_disk(1024, 1024);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  // 1024 pixels at 256 per tile is 4 tiles across; each coarser layer halves
  // that, down to a single tile (#814).
  ASSERT_EQ(3, tile_set->LayerCount());
  for (int layer = 0; layer < tile_set->LayerCount(); layer++) {
    SCOPED_TRACE("layer " + std::to_string(layer));
    multires_image::TileSetLayer * tile_layer = tile_set->GetLayer(layer);
    EXPECT_EQ(4 >> layer, tile_layer->ColumnCount());
    EXPECT_EQ(4 >> layer, tile_layer->RowCount());
  }
}

TEST(TileSet, EachLayerHasAQuarterOfTheTilesOfTheOneBelow)
{
  const TileSetOnDisk on_disk(2048, 2048);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  ASSERT_EQ(4, tile_set->LayerCount());
  for (int layer = 1; layer < tile_set->LayerCount(); layer++) {
    SCOPED_TRACE("layer " + std::to_string(layer));
    multires_image::TileSetLayer * below = tile_set->GetLayer(layer - 1);
    multires_image::TileSetLayer * above = tile_set->GetLayer(layer);
    EXPECT_EQ(
      below->ColumnCount() * below->RowCount(),
      4 * above->ColumnCount() * above->RowCount());
  }
}

TEST(TileSet, RoundsPartialTilesUp)
{
  // Neither edge is a multiple of the tile size, and the image isn't square.
  const TileSetOnDisk on_disk(1000, 600);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  ASSERT_EQ(3, tile_set->LayerCount());
  for (int layer = 0; layer < tile_set->LayerCount(); layer++) {
    SCOPED_TRACE("layer " + std::to_string(layer));
    EXPECT_EQ(TileSetOnDisk::TileCount(1000, layer), tile_set->GetLayer(layer)->ColumnCount());
    EXPECT_EQ(TileSetOnDisk::TileCount(600, layer), tile_set->GetLayer(layer)->RowCount());
  }
}

TEST(TileSet, ImageOfOneTileHasOneLayer)
{
  const TileSetOnDisk on_disk(256, 256);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  ASSERT_EQ(1, tile_set->LayerCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->ColumnCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->RowCount());
}

TEST(TileSet, ImageSmallerThanHalfATileHasOneLayer)
{
  // log2(100 / 256) rounds up to -1, which used to give 0 layers (#1009).
  const TileSetOnDisk on_disk(100, 80);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  ASSERT_EQ(1, tile_set->LayerCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->ColumnCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->RowCount());
}

TEST(TileSet, ImageSmallerThanAQuarterTileHasOneLayer)
{
  // log2(40 / 256) rounds up to -2, which used to give -1 layers and make
  // reserve() throw (#1009).
  const TileSetOnDisk on_disk(40, 30);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);

  ASSERT_EQ(1, tile_set->LayerCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->ColumnCount());
  EXPECT_EQ(1, tile_set->GetLayer(0)->RowCount());
}

TEST(TileSet, FailsWhenTheTileSizeIsZero)
{
  const TileSetOnDisk on_disk(1024, 1024, 0);
  bool loaded = true;
  auto tile_set = Load(on_disk, loaded);
  EXPECT_FALSE(loaded);
}

TEST(TileSet, FailsWhenTheImageHasNoPixels)
{
  // It used to load with no tiles, and drawing it read a tile that wasn't
  // there.
  for (const auto & [width, height] : {std::pair{0, 0}, std::pair{1024, 0}, std::pair{0, 1024}}) {
    const TileSetOnDisk on_disk(width, height);
    bool loaded = true;
    auto tile_set = Load(on_disk, loaded);
    EXPECT_FALSE(loaded) << width << " by " << height;
  }
}

TEST(TileSet, GeographicProjectionIsTheWgs84Frame)
{
  // The package's test.geo uses "geographic", which used to become a
  // /geographic frame that nothing can transform (#1011).
  EXPECT_EQ("wgs84", multires_image::TileSet::ProjectionFrame("geographic"));
  EXPECT_EQ("wgs84", multires_image::TileSet::ProjectionFrame("Geographic"));
  EXPECT_EQ("wgs84", multires_image::TileSet::ProjectionFrame("wgs84"));
  EXPECT_EQ("wgs84", multires_image::TileSet::ProjectionFrame("WGS84"));
  EXPECT_EQ("utm", multires_image::TileSet::ProjectionFrame("utm"));
  EXPECT_EQ("utm", multires_image::TileSet::ProjectionFrame("UTM"));
}

TEST(TileSet, OtherProjectionsAreUsedAsFrames)
{
  EXPECT_EQ("map", multires_image::TileSet::ProjectionFrame("map"));
  EXPECT_EQ("/Base_Link", multires_image::TileSet::ProjectionFrame("/Base_Link"));
  EXPECT_EQ("", multires_image::TileSet::ProjectionFrame(""));
}

TEST(TileSet, FrameComesFromTheGeoFile)
{
  const TileSetOnDisk on_disk(256, 256);
  bool loaded = false;
  auto tile_set = Load(on_disk, loaded);
  ASSERT_TRUE(loaded);
  EXPECT_EQ("utm", tile_set->Frame());
}

TEST(TileSet, PixelSizeDoesNotDependOnTheRotation)
{
  // It came from two opposite corners, which made the pixels of a long image that
  // is rotated look up to eight times as large here (#1325).
  multires_image::test::WithPixelsOfOneMeter(
    [](const TileSetOnDisk & on_disk, double meter) {
      multires_image::TileSet tile_set(on_disk.GeoFile());
      ASSERT_TRUE(tile_set.Load());
      EXPECT_NEAR(1.0, tile_set.PixelSize() / meter, 0.002);
    });
}

TEST(TileSet, PixelSizeIsTheLongerSide)
{
  const TileSetOnDisk on_disk(256, 256);
  on_disk.WriteGeo("utm", QPointF(0.0, 0.0), QPointF(256.0, 0.0), QPointF(0.0, -768.0));
  multires_image::TileSet tile_set(on_disk.GeoFile());
  ASSERT_TRUE(tile_set.Load());
  EXPECT_NEAR(3.0, tile_set.PixelSize(), 1e-4);
}

TEST(TileSet, PicksTheCoarsestLayerWithAPixelPerDevicePixel)
{
  using multires_image::TileSet;
  // Full-resolution pixels of 0.1 m; layer n has pixels of 0.1 * 2^n m.
  EXPECT_EQ(0, TileSet::LayerForScale(0.1, 0.05, 5));
  EXPECT_EQ(0, TileSet::LayerForScale(0.1, 0.2, 5));
  EXPECT_EQ(1, TileSet::LayerForScale(0.1, 0.25, 5));
  EXPECT_EQ(1, TileSet::LayerForScale(0.1, 0.4, 5));
  EXPECT_EQ(2, TileSet::LayerForScale(0.1, 0.5, 5));
  EXPECT_EQ(3, TileSet::LayerForScale(0.1, 1.0, 5));
}

TEST(TileSet, ScaledDisplayPicksAFinerLayer)
{
  // At a device pixel ratio of 2, the same view has half the meters per
  // device pixel, which needs a layer one step finer.  Choosing by logical
  // pixels drew it at half the display's resolution (#1051).
  using multires_image::TileSet;
  const double meters_per_logical_pixel = 0.5;
  EXPECT_EQ(2, TileSet::LayerForScale(0.1, meters_per_logical_pixel, 5));
  EXPECT_EQ(1, TileSet::LayerForScale(0.1, meters_per_logical_pixel / 2.0, 5));
}

TEST(TileSet, LayerStaysInsideTheTileSet)
{
  using multires_image::TileSet;
  EXPECT_EQ(4, TileSet::LayerForScale(0.1, 1000.0, 5));
  EXPECT_EQ(0, TileSet::LayerForScale(0.1, 1000.0, 1));
  EXPECT_EQ(0, TileSet::LayerForScale(0.1, 0.0, 5));
  // A tile set with no extent used to loop forever looking for a layer.
  EXPECT_EQ(4, TileSet::LayerForScale(0.0, 1.0, 5));
}

TEST(TileSet, FailsWhenTheFileIsMissing)
{
  // Some versions of marti_common throw here.  That kept the display from
  // loading its offsets, and saving it then reset them (#1379).
  multires_image::TileSet tile_set("/no/such/image.geo");
  EXPECT_FALSE(tile_set.Load());
}

TEST(TileSet, FailsWhenATileIsMissing)
{
  const TileSetOnDisk on_disk(1024, 1024);
  ASSERT_TRUE(QFile::remove(on_disk.Tiles() + "/layer1/tile00001x00001.png"));

  bool loaded = true;
  auto tile_set = Load(on_disk, loaded);
  EXPECT_FALSE(loaded);
}

TEST(TileSet, FailsWhenALayerIsMissing)
{
  const TileSetOnDisk on_disk(1024, 1024);
  ASSERT_TRUE(QDir(on_disk.Tiles() + "/layer2").removeRecursively());

  bool loaded = true;
  auto tile_set = Load(on_disk, loaded);
  EXPECT_FALSE(loaded);
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
