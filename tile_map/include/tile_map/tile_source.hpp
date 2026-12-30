// *****************************************************************************
//
// Copyright (c) 2015, Southwest Research Institute® (SwRI®)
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

#ifndef TILE_MAP__TILE_SOURCE_HPP_
#define TILE_MAP__TILE_SOURCE_HPP_

#include <QImage>
#include <QObject>
#include <QString>

#include <cstddef>
#include <cstdint>
#include <string>

namespace tile_map
{
/**
 * The part of the world currently on screen, in degrees, and the zoom level
 * it is drawn at.  The defaults describe the whole world at level 0.
 */
/// An imagery tile being drawn, and the GL texture it is drawn with, so the
/// 2.5D layers can drape the same imagery over roofs and treetops.
struct ImageryTile
{
  int32_t level;
  int64_t x;
  int64_t y;
  uint32_t texture;
  /// The tile's URL and its hash, for finding its image in the image cache.
  QString url = QString();
  size_t url_hash = 0;
};

/// An area in degrees.  One that crosses 180 degrees longitude has its west
/// edge east of its east edge.
struct ViewBounds
{
  int32_t level = 0;
  double south = -90.0;
  double west = -180.0;
  double north = 90.0;
  double east = 180.0;

  /// Whether any of it is in an area that doesn't cross 180 degrees.
  bool Overlaps(
    double area_south, double area_west, double area_north, double area_east) const
  {
    if (south > area_north || north < area_south) {
      return false;
    }
    if (west > east) {
      return west <= area_east || east >= area_west;
    }
    return west <= area_east && east >= area_west;
  }
};

/**
   * Represents a network source for map tiles; contains information about how to
   * connect to the source and how to retrieve tiles from it.
   *
   * Implementations of this should be specific to a type of map server such as
   * WMS, WMTS, or TMS, and implement the appropriate methods for retrieiving tiles
   * from those servers.
   */
class TileSource : public QObject
{
  Q_OBJECT

public:
  ~TileSource() override = default;

  virtual const QString & GetBaseUrl() const;

  virtual void SetBaseUrl(const QString & base_url);

  virtual bool IsCustom() const;

  virtual bool IsReady() const {return is_ready_;}

  virtual void SetCustom(bool is_custom);

  virtual int32_t GetMaxZoom() const;

  virtual void SetMaxZoom(int32_t max_zoom);

  virtual int32_t GetMinZoom() const;

  virtual void SetMinZoom(int32_t min_zoom);

  virtual const QString & GetName() const;

  virtual void SetName(const QString & name);

  /**
   * Generates a hash that uniquely identifies the tile from this source at the
   * specified level and coordinates.
   * @param level The zoom level
   * @param x The X coordinate
   * @param y The Y coordinate
   * @return A hash identifying the tile
   */
  virtual size_t GenerateTileHash(int32_t level, int64_t x, int64_t y) = 0;

  /**
   * Generates an HTTP or HTTPS URL that refers to a map tile from this source
   * at the given level and x and y coordinates.
   * @param level The zoom level
   * @param x The x coordinate
   * @param y The y coordinate
   * @return A URL referring to the map tile
   */
  virtual QString GenerateTileUrl(int32_t level, int64_t x, int64_t y) = 0;

  /**
   * Returns a string identifying the type of map source ("wmts", "bing", etc.)
   * @return
   */
  virtual QString GetType() const = 0;

  /**
   * The credit line that the source's terms of use require on the map, or an
   * empty string if it needs none.  Most sources have a fixed line; Bing's
   * depends on which imagery providers cover the area being shown.
   * @param view The area currently on screen
   * @return The attribution text
   */
  virtual QString GetAttribution(const ViewBounds & view) const;

  virtual void SetAttribution(const QString & attribution);

  /**
   * A logo that the terms of use require next to the attribution, or a null
   * image if there is none.
   */
  virtual QImage GetAttributionLogo() const;

  /**
   * Asks the tile server for limits it publishes about itself, such as the
   * deepest zoom level it has tiles for.  Called when the source is selected;
   * sources whose servers publish nothing leave this as a no-op.
   */
  virtual void RequestServiceLimits() {}

  /**
   * The deepest zoom level tile_map can handle.  Bing quadkeys are built
   * with a 32-bit mask, so anything past 31 would overflow; 30 is already
   * far finer (about 0.15 mm/pixel) than any imagery a server will have.
   */
  static constexpr int32_t MAX_SUPPORTED_ZOOM = 30;

  /**
   * Changes whenever GenerateTileUrl() or GenerateTileHash() may give
   * different results for the same tile, such as when an API key is set.
   * Tiles keep the URL and hash they were made with, so a view compares this
   * with the value it made its tiles at to know when to make them again.
   */
  uint64_t TileRevision() const {return tile_revision_;}

Q_SIGNALS:
  void ErrorMessage(const std::string & error_msg) const;
  void InfoMessage(const std::string & info_msg) const;
  /// GetMaxZoom() changed after the source was created.
  void MaxZoomChanged() const;

protected:
  TileSource()
  : is_custom_(false),
    is_ready_(true),
    max_zoom_(20),
    min_zoom_(0)
  {}

  /// Call when the tile URLs or hashes change; see TileRevision().
  void TileUrlsChanged() {++tile_revision_;}

  QString attribution_;
  QString base_url_;
  bool is_custom_;
  bool is_ready_;
  int32_t max_zoom_;
  int32_t min_zoom_;
  QString name_;

private:
  uint64_t tile_revision_ = 0;
};
}  // namespace tile_map

#endif  // TILE_MAP__TILE_SOURCE_HPP_
