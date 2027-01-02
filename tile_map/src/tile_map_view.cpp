// *****************************************************************************
//
// Copyright (c) 2015-2025, Southwest Research Institute® (SwRI®)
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

#include <tile_map/tile_map_view.hpp>

#include <QOpenGLFunctions>
#include <QOpenGLTexture>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "swri_math_util/constants.h"
#include "swri_math_util/trig_util.h"
#include "swri_transform_util/earth_constants.h"
#include "swri_transform_util/transform.h"
#include <tile_map/image_cache.hpp>
#include <tile_map/terrain.hpp>
#include <tile_map/texture_cache.hpp>
#include <tile_map/tile_source.hpp>

namespace tile_map
{
namespace
{
/// The `count` columns of tiles at `level` from column `left` on, which can be
/// past either edge of the map.  The map is the same past 180 degrees longitude
/// as from the other side, so they wrap around, without repeating any.
std::vector<int64_t> Columns(int32_t level, int64_t left, int64_t count)
{
  const int64_t all = int64_t{1} << level;
  if (count >= all) {
    left = 0;
    count = all;
  }
  std::vector<int64_t> columns;
  for (int64_t i = 0; i < count; i++) {
    columns.push_back(WrapColumn(level, left + i));
  }
  return columns;
}
}  // namespace

TileMapView::TileMapView(rclcpp::Logger logger, const QString & cache_dir)
: level_(-1),
  width_(100),
  height_(100),
  logger_(logger)
{
  ImageCachePtr image_cache = std::make_shared<ImageCache>(cache_dir, 4096, logger);
  tile_cache_ = std::make_shared<TextureCache>(image_cache, 512, logger);
}

bool TileMapView::IsReady()
{
  return tile_source_ && tile_source_->IsReady();
}

void TileMapView::ResetCache()
{
  tile_cache_->Clear();
  // The tiles in view have their textures, and would put them back into the
  // cache later.  Without a size, the next SetView() makes them again.
  tiles_.clear();
  precache_.clear();
  size_ = 0;
  ++texture_revision_;
}

ImageCachePtr TileMapView::GetImageCache()
{
  return tile_cache_->GetImageCache();
}

bool TileMapView::GetCenterTile(int32_t & level, int64_t & x, int64_t & y) const
{
  // level_ is reset to -1 whenever the source changes and is only assigned a
  // real value by SetView().
  if (level_ < 0) {
    return false;
  }

  level = level_;
  x = center_x_;
  y = center_y_;
  return true;
}

void TileMapView::SetImageFilter(TextureCache::ImageFilter filter)
{
  tile_cache_->SetImageFilter(std::move(filter));
}

std::vector<ImageryTile> TileMapView::DrawnTiles() const
{
  std::vector<ImageryTile> drawn;
  auto add = [&drawn](const std::vector<Tile> & tiles) {
      for (const Tile & tile : tiles) {
        if (tile.texture && tile.texture->GetTexture()) {
          drawn.push_back(
            {tile.level, tile.x, tile.y,
              static_cast<uint32_t>(tile.texture->GetTexture()->textureId()), tile.url,
              tile.url_hash});
        }
      }
    };
  add(tiles_);
  if (draw_precache_) {
    add(precache_);
  }
  return drawn;
}

void TileMapView::RefreshTextures()
{
  ++texture_revision_;
  for (auto & tile : tiles_) {
    tile.texture.reset();
  }
  for (auto & tile : precache_) {
    tile.texture.reset();
  }
  tile_cache_->ClearTextures();
}

void TileMapView::SetLogger(rclcpp::Logger logger)
{
  logger_ = logger;
  tile_cache_->SetLogger(logger_);
}

std::shared_ptr<TileSource> TileMapView::GetTileSource() const
{
  return tile_source_;
}

void TileMapView::SetTileSource(const std::shared_ptr<TileSource> & tile_source)
{
  tile_source_ = tile_source;
  level_ = -1;
  source_revision_ = tile_source_ ? tile_source_->TileRevision() : 0;
  ++texture_revision_;
  // Clear existing tiles to avoid using stale textures from the old source
  // which can cause segfaults when switching tile sources
  for (auto & tile : tiles_) {
    tile_cache_->AddTexture(tile.texture);
  }
  tiles_.clear();
  for (auto & tile : precache_) {
    tile_cache_->AddTexture(tile.texture);
  }
  precache_.clear();
}

bool TileMapView::TilesAreStale() const
{
  return tile_source_ && tile_source_->TileRevision() != source_revision_;
}

void TileMapView::SetTransform(const swri_transform_util::Transform & transform)
{
  // Reprojecting every tile corner is not free and this runs once per frame,
  // so skip the work when the new transform is interchangeable with the one
  // the tiles were already projected with. Comparing origins and orientations
  // is not enough to tell this because a WGS84 transform onto an unrotated
  // local XY frame originating at lat/lon (0, 0) shares both with the identity
  // transform. The lat/lon (0,0) is especially important for Gazebo that tends
  // to use this transform. This asks the transform implementation itself.
  // Without Transform::operator== (swri_transform_util < 3.10.0) there is no
  // reliable way to tell, so always reproject.
#ifdef TILE_MAP_HAVE_TRANSFORM_EQUALITY
  if (transform == transform_) {
    return;
  }
#endif

  transform_ = transform;

  for (auto & tile : tiles_) {
    for (size_t j = 0; j < tile.points_t.size(); j++) {
      tile.points_t[j] = transform_ * tile.points[j];
    }
  }

  for (auto & i : precache_) {
    for (size_t j = 0; j < i.points_t.size(); j++) {
      i.points_t[j] = transform_ * i.points[j];
    }
  }
}

void TileMapView::SetView(
  double latitude,
  double longitude,
  double scale,
  int32_t width,
  int32_t height)
{
  // The tile numbers below couldn't be worked out from these.
  if (!std::isfinite(latitude) || !std::isfinite(longitude) || !std::isfinite(scale) ||
    scale <= 0.0)
  {
    return;
  }
  latitude = std::clamp(latitude, -MAX_LATITUDE, MAX_LATITUDE);
  longitude = std::clamp(longitude, -180.0, 180.0);

  double lat = swri_math_util::ToRadians(latitude);

  // Calculate the current zoom level:
  //
  // According to http://wiki.openstreetmap.org/wiki/Zoom_levels:
  //   meters_per_pixel = earth_circumference * cos(lat) / 2^(level + 8)
  //
  // Therefore,
  //   level = log2(earth_circumference * cos(lat) / meters_per_pixel) - 8
  //
  double lat_circumference =
    swri_transform_util::_earth_equator_circumference * std::cos(lat) / scale;
  int32_t level = std::min(
    tile_source_->GetMaxZoom(),
    std::max(
      tile_source_->GetMinZoom(),
      static_cast<int32_t>(std::ceil(std::log(lat_circumference) / std::log(2) - 8))));
  int64_t max_size = std::pow(2, level);

  int64_t center_x = std::min(
    max_size - 1, static_cast<int64_t>(
      std::floor(((longitude + 180.0) / 360.0) * std::pow(2.0, level))));
  int64_t center_y = std::min(
    max_size - 1, static_cast<int64_t>(
      std::floor(
        (1.0 - std::log(std::tan(lat) + 1.0 / std::cos(lat)) / swri_math_util::_pi) / 2.0 *
        std::pow(2.0, level))));

  width_ = width;
  height_ = height;

  double max_dimension = std::max(width, height);

  double meters_per_pixel = swri_transform_util::_earth_equator_circumference * std::cos(lat) /
    std::pow(2, level + 8);
  double tile_size = 256.0 * (meters_per_pixel / scale);

  int64_t size = std::max(
    static_cast<int64_t>(1L), std::min(
      max_size, static_cast<int64_t>(
        std::ceil(0.5 * max_dimension / tile_size) * 2 + 1)));

  if (size > 50) {
    RCLCPP_ERROR(logger_, "Invalid map size: %ld", size);
    return;
  }

  if (size_ != size || level_ != level || center_x_ != center_x || center_y_ != center_y ||
    TilesAreStale())
  {
    ++texture_revision_;
    source_revision_ = tile_source_->TileRevision();
    size_ = size;
    level_ = level;
    center_x_ = center_x;
    center_y_ = center_y;

    int64_t top = std::max(static_cast<int64_t>(0L), center_y_ - size_ / 2);
    int64_t bottom = std::min(max_size, top + size_);

    for (auto & tile : tiles_) {
      tile_cache_->AddTexture(tile.texture);
    }
    tiles_.clear();

    const std::vector<int64_t> columns = Columns(level_, center_x_ - size_ / 2, size_);
    for (int64_t i = top; i < bottom; i++) {
      for (const int64_t j : columns) {
        Tile tile;
        InitializeTile(level_, j, i, tile, 10000);
        tiles_.push_back(tile);
      }
    }

    for (auto & i : precache_) {
      tile_cache_->AddTexture(i.texture);
    }
    precache_.clear();

    if (level_ > 0) {
      int64_t precache_x = std::floor(((longitude + 180.0) / 360.0) * std::pow(2.0, level - 1));
      int64_t precache_y =
        std::floor(
        (1.0 - std::log(
          std::tan(lat) + 1.0 / std::cos(
            lat)) / swri_math_util::_pi) / 2.0 * std::pow(2.0, level - 1));

      int64_t precache_max_size = std::pow(2, level - 1);

      int64_t precache_top = std::max(static_cast<int64_t>(0L), precache_y - (size_ - 1) / 2);
      int64_t precache_bottom = std::min(precache_max_size, precache_top + size_);

      const std::vector<int64_t> precache_columns =
        Columns(level_ - 1, precache_x - (size_ - 1) / 2, size_);
      for (int64_t i = precache_top; i < precache_bottom; i++) {
        for (const int64_t j : precache_columns) {
          Tile tile;
          InitializeTile(level_ - 1, j, i, tile, 0);
          precache_.push_back(tile);
        }
      }
    }

    tile_cache_->IncrementFrame();
  }
}

void TileMapView::DrawTiles(std::vector<Tile> & tiles, int priority)
{
  for (auto & tile : tiles) {
    TexturePtr & texture = tile.texture;

    if (!texture) {
      bool failed;
      texture = tile_cache_->GetTexture(tile.url_hash, tile.url, failed, priority);
      if (texture) {
        ++texture_revision_;
      }
    }

    if (texture) {
      texture->GetTexture()->bind();

      glBegin(GL_TRIANGLES);

      glColor4f(1.0f, 1.0f, 1.0f, 1.0f);

      for (int32_t row = 0; row < tile.subdiv_count; row++) {
        for (int32_t col = 0; col < tile.subdiv_count; col++) {
          double u_0 = col * tile.subwidth;
          double v_0 = 1.0 - row * tile.subwidth;
          double u_1 = (col + 1.0) * tile.subwidth;
          double v_1 = 1.0 - (row + 1.0) * tile.subwidth;

          const tf2::Vector3 & tl = tile.points_t[row * (tile.subdiv_count + 1) + col];
          const tf2::Vector3 & tr = tile.points_t[row * (tile.subdiv_count + 1) + col + 1];
          const tf2::Vector3 & br = tile.points_t[(row + 1) * (tile.subdiv_count + 1) + col + 1];
          const tf2::Vector3 & bl = tile.points_t[(row + 1) * (tile.subdiv_count + 1) + col];

          // Triangle 1
          glTexCoord2f(u_0, v_0); glVertex2d(tl.x(), tl.y());
          glTexCoord2f(u_1, v_0); glVertex2d(tr.x(), tr.y());
          glTexCoord2f(u_1, v_1); glVertex2d(br.x(), br.y());

          // Triangle 2
          glTexCoord2f(u_0, v_0); glVertex2d(tl.x(), tl.y());
          glTexCoord2f(u_1, v_1); glVertex2d(br.x(), br.y());
          glTexCoord2f(u_0, v_1); glVertex2d(bl.x(), bl.y());
        }
      }

      glEnd();

      texture->GetTexture()->release();
    }
  }
}

void TileMapView::Draw()
{
  if (!gl_initialized_) {
    initializeOpenGLFunctions();
    gl_initialized_ = true;
  }
  if (!tile_source_) {
    return;
  }

  glEnable(GL_TEXTURE_2D);

  if (draw_precache_) {
    DrawTiles(precache_, 0);
  }
  DrawTiles(tiles_, 10000);

  glDisable(GL_TEXTURE_2D);
}

void TileMapView::ToLatLon(int32_t level, double x, double y, double & latitude, double & longitude)
{
  double n = std::pow(2, level);
  longitude = x / n * 360.0 - 180.0;

  double r = swri_math_util::_pi - swri_math_util::_2pi * y / n;
  latitude = swri_math_util::_rad_2_deg * std::atan(0.5 * (std::exp(r) - std::exp(-r)));
}

void TileMapView::InitializeTile(int32_t level, int64_t x, int64_t y, Tile & tile, int priority)
{
  tile.url = tile_source_->GenerateTileUrl(level, x, y);

  tile.url_hash = tile_source_->GenerateTileHash(level, x, y);

  tile.level = level;
  tile.x = x;
  tile.y = y;

  bool failed;
  tile.texture = tile_cache_->GetTexture(tile.url_hash, tile.url, failed, priority);

  // Tiles at the lowest zoom levels span enough of the globe that the Mercator
  // projection curves noticeably across them, so they are drawn as a grid of
  // quads that follows the curve rather than as a single quad. The grid has to
  // cover exactly one tile, in both geometry and texture coordinates, so the
  // width of a quad is one divided by the number of quads along an edge.
  // Deriving subwidth from subdiv_count keeps the two from disagreeing.
  int32_t subdivs = std::max(0, 4 - level);
  tile.subdiv_count = std::pow(2, subdivs);
  tile.subwidth = 1.0 / tile.subdiv_count;
  for (int32_t row = 0; row <= tile.subdiv_count; row++) {
    for (int32_t col = 0; col <= tile.subdiv_count; col++) {
      double t_lat, t_lon;
      ToLatLon(level, x + col * tile.subwidth, y + row * tile.subwidth, t_lat, t_lon);
      tile.points.emplace_back(tf2::Vector3(t_lon, t_lat, 0));
    }
  }

  tile.points_t = tile.points;
  for (auto & i : tile.points_t) {
    i = transform_ * i;
  }
}
}  // namespace tile_map
