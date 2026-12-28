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
#include <QOpenGLWidget>
#include <QtGlobal>

#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <multires_image/tile.hpp>
#include <multires_image/tile_cache.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>

#include "tile_set_on_disk.hpp"

namespace
{
using multires_image::test::TileSetOnDisk;
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

/// Aborts the test binary if it outlives @p timeout, so a deadlock fails the
/// test instead of hanging it.
class Watchdog
{
public:
  explicit Watchdog(std::chrono::seconds timeout)
  : thread_([this, timeout] {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!stopped_.wait_for(lock, timeout, [this] {return stop_;})) {
          std::fprintf(
            stderr, "Deadlocked: still waiting after %ds\n",
            static_cast<int>(timeout.count()));
          std::abort();
        }
      })
  {
  }

  ~Watchdog()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    stopped_.notify_all();
    thread_.join();
  }

private:
  std::mutex mutex_;
  std::condition_variable stopped_;
  bool stop_ = false;
  std::thread thread_;
};

class TileCacheTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    tile_set_ = std::make_unique<multires_image::TileSet>(on_disk_.GeoFile());
    ASSERT_TRUE(tile_set_->Load());
    ASSERT_EQ(1, tile_set_->LayerCount());
  }

  // A single tile, which the .geo file places at (1000, 2000) to (1256, 1744).
  const TileSetOnDisk on_disk_{256, 256};
  std::unique_ptr<multires_image::TileSet> tile_set_;
  QOpenGLWidget widget_;
};
}  // namespace

TEST_F(TileCacheTest, DestroysWithoutWaitingOutTheFreeThread)
{
  auto cache = std::make_unique<multires_image::TileCache>(tile_set_.get(), &widget_);
  // Let the free thread finish its first pass and go to sleep.
  std::this_thread::sleep_for(100ms);

  const auto start = std::chrono::steady_clock::now();
  cache.reset();
  // The free thread sleeps 2 s between passes (#1009).
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
}

TEST_F(TileCacheTest, DestroysWhileAThreadWaitsOnATexture)
{
  auto cache = std::make_unique<multires_image::TileCache>(tile_set_.get(), &widget_);

  // The cache thread loads the tile's image, then blocks until this thread
  // makes the texture, which it can't do while this test isn't running an
  // event loop.
  cache->Precache(1128.0, 1872.0);
  std::this_thread::sleep_for(500ms);

  {
    // ~TileCache() used to wait for the cache thread while it waited on this
    // thread (#1009).
    const Watchdog watchdog(10s);
    cache.reset();
  }

  multires_image::Tile * tile = tile_set_->GetLayer(0)->GetTile(0, 0);
  EXPECT_FALSE(tile->Failed());
  // Nothing would draw a texture made during shutdown.
  EXPECT_FALSE(tile->TextureLoaded());
}

TEST_F(TileCacheTest, MakesNoTextureWithoutACanvasContext)
{
  // The texture slots run from the event loop, where the canvas's context
  // needn't be current.  With none current, making the texture dereferenced a
  // null context.  widget_ is never shown, so it has no context at all.
  multires_image::TileCache cache(tile_set_.get(), &widget_);
  multires_image::Tile * tile = tile_set_->GetLayer(0)->GetTile(0, 0);
  ASSERT_TRUE(tile->LoadImageToMemory());

  cache.LoadTextureSlot(tile);
  EXPECT_FALSE(tile->TextureLoaded());
  EXPECT_FALSE(tile->Failed());
  cache.DeleteTextureSlot(tile);
}

TEST_F(TileCacheTest, MakesNoTextureOnceTheCanvasIsGone)
{
  auto canvas = std::make_unique<QOpenGLWidget>();
  multires_image::TileCache cache(tile_set_.get(), canvas.get());
  multires_image::Tile * tile = tile_set_->GetLayer(0)->GetTile(0, 0);
  ASSERT_TRUE(tile->LoadImageToMemory());

  canvas.reset();
  cache.LoadTextureSlot(tile);
  EXPECT_FALSE(tile->TextureLoaded());
  cache.DeleteTextureSlot(tile);
}

TEST(TileCacheProximity, NeedsTheRowAndTheColumnNearby)
{
  // 8 by 8 tiles in the full-resolution layer.
  const TileSetOnDisk on_disk(2048, 2048);
  multires_image::TileSet tile_set(on_disk.GeoFile());
  ASSERT_TRUE(tile_set.Load());
  QOpenGLWidget widget;
  multires_image::TileCache cache(&tile_set, &widget);

  // The middle of the top left tile.
  cache.Precache(1128.0, 1872.0);
  multires_image::TileSetLayer * layer = tile_set.GetLayer(0);

  EXPECT_TRUE(cache.IsNear(*layer->GetTile(0, 0), 3));
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(3, 3), 3));
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(3, 0), 3));
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(0, 3), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(4, 4), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(4, 0), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(0, 4), 3));

  // A tile in the same row but far across used to count as near (#1010).
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(7, 0), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(0, 7), 3));

  // The radius the free thread keeps textures within.
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(6, 6), 6));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(7, 0), 6));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(0, 7), 6));

  // Ten tiles past the right edge, in the top row: the views draw the tiles
  // along the edge, so those count from the nearest one.
  cache.Precache(1000.0 + 18 * 256 + 128, 1872.0);
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(7, 0), 3));
  EXPECT_TRUE(cache.IsNear(*layer->GetTile(4, 3), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(3, 0), 3));
  EXPECT_FALSE(cache.IsNear(*layer->GetTile(7, 4), 3));
}

TEST(TilesInView, CoversAWideView)
{
  // 16 by 4 tiles in the full-resolution layer, of 256 units each.
  const TileSetOnDisk on_disk(4096, 1024);
  multires_image::TileSet tile_set(on_disk.GeoFile());
  ASSERT_TRUE(tile_set.Load());
  multires_image::TileSetLayer * layer = tile_set.GetLayer(0);

  // Centered on column 8 and row 1.  The views used to stop 2 or 3 tiles from
  // the center however wide the view was, which left its edges blurry (#1214).
  const double x = 1000.0 + 8 * 256 + 128;
  const double y = 2000.0 - 256 - 128;
  multires_image::TileRange range = layer->TilesInView(x, y, 5 * 256, 100.0, 1);
  EXPECT_EQ(3, range.start_column);
  EXPECT_EQ(13, range.end_column);
  EXPECT_EQ(0, range.start_row);
  EXPECT_EQ(2, range.end_row);
  EXPECT_EQ(5, range.radius);

  // Never less than the smallest radius.
  range = layer->TilesInView(x, y, 1.0, 1.0, 2);
  EXPECT_EQ(6, range.start_column);
  EXPECT_EQ(10, range.end_column);
  EXPECT_EQ(0, range.start_row);
  EXPECT_EQ(3, range.end_row);
  EXPECT_EQ(2, range.radius);

  // Never past the layer, from inside or outside the image.
  range = layer->TilesInView(x, y, 1e9, 1e9, 2);
  EXPECT_EQ(0, range.start_column);
  EXPECT_EQ(15, range.end_column);
  EXPECT_EQ(0, range.start_row);
  EXPECT_EQ(3, range.end_row);
  range = layer->TilesInView(1000.0 + 40 * 256, y, 128.0, 128.0, 2);
  EXPECT_EQ(13, range.start_column);
  EXPECT_EQ(15, range.end_column);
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
