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

#ifndef TILE_MAP__BING_SOURCE_HPP_
#define TILE_MAP__BING_SOURCE_HPP_

#include <QByteArray>
#include <QImage>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QObject>
#include <QString>

#include <cstddef>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "tile_source.hpp"

namespace tile_map
{
class BingSource : public TileSource
{
  Q_OBJECT

public:
  /**
   * Initializes a Bing map source with a given name.
   *
   * Note that currently, only a single, hard-coded Bing map source is supported.
   * There's only one Bing Maps, after all.
   * In the future, though, it would probably make sense to extend its
   * functionality to allow pulling different tile sets from Bing.
   * @param name The name the source will appear as in the combo box.
   */
  explicit BingSource(const QString & name);

  /**
   * Generates a unique hash that identifies the tile as the given coordinates.
   *
   * Note that Bing Maps tiles could potentially be pulled from one of many
   * different servers, depending on the subdomain list given to us after we
   * authenticate with our API Key.  That means the exact URL to any given tile
   * should not be used as part of the hash, because there are many valid URLs
   * for a tile.
   * @param level The zoom level
   * @param x The X coordinate
   * @param y The Y coordinate
   * @return A hash that uniquely identifies this tile
   */
  size_t GenerateTileHash(int32_t level, int64_t x, int64_t y) override;

  /**
   * Generates a URL that will retrieve a tile for the given coordinates.
   *
   * Since Bing can give us a list of subdomains to pull tiles from, the
   * exact subdomain for a tile is chosen at random every time this function
   * is called.  That means you are not guaranteed to get the same URL for a
   * tile every time you call this function.
   * @param level The zoom level
   * @param x The X coordinate
   * @param y The Y coordinate
   * @return A URL that points to this tile
   */
  QString GenerateTileUrl(int32_t level, int64_t x, int64_t y) override;

  QString GetType() const override;

  /**
   * Bing's terms of use require crediting the imagery providers whose
   * coverage overlaps the area on screen.  The providers come from the
   * metadata fetched when the API key is set, so this is empty until then.
   * @param view The area currently on screen
   * @return The providers' credits, separated by commas
   */
  QString GetAttribution(const ViewBounds & view) const override;

  /**
   * The Bing logo, which the terms of use require next to the provider
   * credits.  Null until it has been downloaded after the API key is set.
   */
  QImage GetAttributionLogo() const override;

  QString GetApiKey() const;

  /**
   * Bing requires an API key in order to access its tiles.  The key provided
   * will determine the URL we use to retrieve map tiles, so setting the API
   * key will also cause this object to make a network request to the Bing Map
   * server to get the appropriate URL.  An empty key clears it, and no tiles
   * are available until another one is set.
   *
   * More information about getting an API key:
   * https://msdn.microsoft.com/en-us/library/ff428642.aspx
   * @param api_key A valid Bing Maps key
   */
  void SetApiKey(const QString & api_key);

  /// Why there are no tiles for the key, such as that Bing rejected it.  Empty
  /// if there are, or while waiting for Bing's reply.
  const std::string & Error() const {return error_;}

  static const QString BING_TYPE;

protected Q_SLOTS:
  void ReplyFinished(QNetworkReply * reply);

protected:
  /**
   * Bing Maps identifies tiles using a quadkey that is generated from the zoom
   * level and x and y coordinates.  Details on how the quadkey is generated can
   * be found here:
   * https://msdn.microsoft.com/en-us/library/bb259689.aspx
   *
   * @param level The zoom level
   * @param x The X coordinate
   * @param y The Y coordinate
   * @return The quadkey that represents the tile at the requested location
   */
  QString GenerateQuadKey(int32_t level, int64_t x, int64_t y) const;

  /**
   * Reads the tile URL, subdomains, imagery providers and logo URL from an
   * Imagery Metadata response, and starts the logo download.
   * @param reply The body of the response
   */
  void HandleMetadata(const QByteArray & reply);

  /// Emits ErrorMessage(), and keeps the message for Error().
  void Fail(const std::string & message);

  /// Part of the world, and range of zoom levels, that a provider covers.
  struct CoverageArea
  {
    int32_t zoom_min;
    int32_t zoom_max;
    double south;
    double west;
    double north;
    double east;
  };

  struct ImageryProvider
  {
    QString attribution;
    std::vector<CoverageArea> coverage_areas;
  };

  QString api_key_;
  /// Incremented whenever the key is set, so that replies to requests made
  /// before that are ignored.
  int generation_ = 0;
  std::string error_;
  QImage logo_;
  std::vector<ImageryProvider> providers_;
  std::hash<std::string> hash_;
  QNetworkAccessManager network_manager_;
  std::mt19937 rng_;
  std::vector<QString> subdomains_;
  QString tile_url_;

  static const std::string BING_ATTRIBUTION_KEY;
  static const std::string BING_BBOX_KEY;
  static const std::string BING_BRAND_LOGO_URI_KEY;
  static const std::string BING_COVERAGE_AREAS_KEY;
  static const std::string BING_IMAGE_URL_KEY;
  static const std::string BING_IMAGERY_PROVIDERS_KEY;
  static const std::string BING_IMAGE_URL_SUBDOMAIN_KEY;
  static const std::string BING_RESOURCE_SET_KEY;
  static const std::string BING_RESOURCE_KEY;
  static const std::string BING_STATUS_CODE_KEY;
  static const std::string BING_ZOOM_MAX_KEY;
  static const std::string BING_ZOOM_MIN_KEY;
};
}  // namespace tile_map

#endif  // TILE_MAP__BING_SOURCE_HPP_
