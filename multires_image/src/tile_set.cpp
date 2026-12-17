// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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

#include <multires_image/tile_set.hpp>

// QT libraries
#include <QDir>
#include <QString>

// C++ standard libraries
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <string>

#include <multires_image/tile_set_layer.hpp>
#include "swri_transform_util/frames.h"
#include "swri_transform_util/georeference.h"

namespace multires_image
{
std::string TileSet::ProjectionFrame(const std::string & projection)
{
  std::string lower = projection;
  std::transform(
    lower.begin(), lower.end(), lower.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});

  if (lower == "wgs84" || lower == "geographic") {
    return swri_transform_util::_wgs84_frame;
  }
  if (lower == "utm") {
    return swri_transform_util::_utm_frame;
  }
  return projection;
}

int TileSet::LayerForScale(double min_scale, double scale, int layer_count)
{
  // Each layer halves the resolution of the one below it.
  int layer = 0;
  while (layer + 1 < layer_count && min_scale * std::pow(2.0, layer + 1) < scale) {
    layer++;
  }
  return layer;
}

TileSet::TileSet(const std::string & geofile)
: m_geo(geofile),
  m_extension("jpg")
{
}

TileSet::TileSet(const std::string & geofile, const std::string extension)
: m_geo(geofile),
  m_extension(extension)
{
}

TileSet::TileSet(const swri_transform_util::GeoReference & georeference)
: m_geo(georeference),
  m_extension("jpg")
{
}

TileSet::TileSet(
  const swri_transform_util::GeoReference & georeference,
  const std::string extension)
: m_geo(georeference),
  m_extension(extension)
{
}

TileSet::~TileSet()
{
  // Free each of the layers.
  for (auto & m_layer : m_layers) {
    delete m_layer;
  }
}

bool TileSet::Load()
{
  if (!m_geo.Load()) {
    return false;
  }

  m_cacheDir = m_geo.Path();
  m_width = m_geo.Width();
  m_height = m_geo.Height();
  m_tileSize = m_geo.TileSize();
  m_extension = m_geo.Extension();

  if (m_tileSize <= 0) {
    return false;
  }

  // An image without pixels has no tiles, and drawing reads the first tile
  // of the top layer.  A width or height past int's range is negative here.
  if (m_width <= 0 || m_height <= 0) {
    return false;
  }

  // Each layer halves the resolution of the one below it, up to the first
  // layer that fits in a single tile.  An image no bigger than a tile has only
  // the full-resolution layer.
  m_layerCount = 1;
  for (int64_t dim = std::max(m_width, m_height); dim > m_tileSize; dim = (dim + 1) / 2) {
    m_layerCount++;
  }
  m_layers.reserve(m_layerCount);

  // Check if the cache directory for this image exists.
  QDir directory(m_cacheDir.c_str());
  if (!directory.exists()) {
    return false;
  }

  // Load each layer.
  for (int i = 0; i < m_layerCount; i++) {
    QString layerNum = QString::number(i);

    // Check if this layer exists in the cache.
    QDir layerDir(directory.absolutePath() + "/layer" + layerNum);
    if (!layerDir.exists(layerDir.absolutePath())) {
      return false;
    }

    // Load the base layer.
    m_layers.push_back(
      new TileSetLayer(
        m_geo, layerDir.absolutePath().toStdString(), m_tileSize,
        i));

    if (!m_layers[i]->Load(m_extension)) {
      return false;
    }
  }

  return true;
}
}  // namespace multires_image
