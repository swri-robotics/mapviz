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

#ifndef TILE_SET_ON_DISK_HPP_
#define TILE_SET_ON_DISK_HPP_

#include <gtest/gtest.h>
#include <QChar>
#include <QDir>
#include <QFile>
#include <QIODevice>
#include <QImage>
#include <QPointF>
#include <QString>
#include <QTemporaryDir>
#include <Qt>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <string>

namespace multires_image
{
namespace test
{
constexpr int kTileSize = 256;

/// A tile set on disk, laid out the way multires_image expects: a .geo file
/// next to a directory holding layer0 (full resolution), layer1 (half), and so
/// on, each holding tileRRRRRxCCCCC.png files.
class TileSetOnDisk
{
public:
  /// @p geo_tile_size is the tile size the .geo file claims; the tiles on disk
  /// are always kTileSize.  The image is turned counterclockwise by @p rotation,
  /// in radians, around its first pixel.
  TileSetOnDisk(int width, int height, int geo_tile_size = kTileSize, double rotation = 0.0)
  : width_(width), height_(height), geo_tile_size_(geo_tile_size)
  {
    // An image no bigger than a tile has only the full-resolution layer.
    int layers = 1;
    for (int pixels = std::max(width, height); pixels > kTileSize; pixels = (pixels + 1) / 2) {
      layers++;
    }
    QImage tile(kTileSize, kTileSize, QImage::Format_RGB32);
    tile.fill(Qt::gray);

    for (int layer = 0; layer < layers; layer++) {
      const QString layer_dir = Tiles() + "/layer" + QString::number(layer);
      QDir().mkpath(layer_dir);
      const int columns = TileCount(width, layer);
      const int rows = TileCount(height, layer);
      for (int row = 0; row < rows; row++) {
        for (int column = 0; column < columns; column++) {
          tile.save(TileFile(layer, column, row));
        }
      }
    }

    WriteGeo(
      "utm", QPointF(1000.0, 2000.0),
      QPointF(1000.0 + width * std::cos(rotation), 2000.0 + width * std::sin(rotation)),
      QPointF(1000.0 + height * std::sin(rotation), 2000.0 - height * std::cos(rotation)));
  }

  /// Places the image: where its top left, top right and bottom left corners are,
  /// in the coordinates of @p projection.
  void WriteGeo(
    const QString & projection, const QPointF & top_left, const QPointF & top_right,
    const QPointF & bottom_left) const
  {
    const auto point = [](int column, int row, const QPointF & corner) {
        return QString("  - point: [%1, %2, %3, %4]\n").arg(column).arg(row)
               .arg(corner.x(), 0, 'f', 9).arg(corner.y(), 0, 'f', 9);
      };
    QFile geo(QString::fromStdString(GeoFile()));
    EXPECT_TRUE(geo.open(QIODevice::WriteOnly | QIODevice::Text));
    geo.write(
      (QString(
        "image_path: tiles\n"
        "image_width: %1\n"
        "image_height: %2\n"
        "tile_size: %3\n"
        "extension: png\n"
        "datum: WGS84\n"
        "projection: %4\n"
        "tiepoints:\n").arg(width_).arg(height_).arg(geo_tile_size_).arg(projection) +
      point(0, 0, top_left) + point(width_, 0, top_right) + point(0, height_, bottom_left))
      .toUtf8());
  }

  /// Tiles along one edge of a layer, which halves the resolution per layer.
  static int TileCount(int pixels, int layer)
  {
    const double layer_pixels = std::ceil(pixels / std::pow(2.0, layer));
    return static_cast<int>(std::ceil(layer_pixels / kTileSize));
  }

  std::string GeoFile() const {return (dir_.path() + "/image.geo").toStdString();}
  QString Tiles() const {return dir_.path() + "/tiles";}
  QString TileFile(int layer, int column, int row) const
  {
    return Tiles() + QString("/layer%1/tile%2x%3.png").arg(layer)
           .arg(row, 5, 10, QChar('0')).arg(column, 5, 10, QChar('0'));
  }

private:
  int width_;
  int height_;
  int geo_tile_size_;
  QTemporaryDir dir_;
};

/// Calls @p check with tile sets whose full-resolution pixels are 1 m wide and
/// high: a long image, not rotated and rotated, and wgs84 ones far north, where a
/// degree of longitude is half as long as one of latitude.  It gets the length of a
/// meter in the units of y too.
template<typename Check>
void WithPixelsOfOneMeter(const Check & check)
{
  for (const double degrees : {0.0, 30.0, 45.0, 90.0, 180.0, 300.0}) {
    SCOPED_TRACE(degrees);
    check(TileSetOnDisk(4096, 512, kTileSize, degrees * M_PI / 180.0), 1.0);
  }

  const double meter = 180.0 / (M_PI * 6371009.0);
  const QPointF corner(10.0, 60.0);
  const TileSetOnDisk image(4096, 512);
  {
    SCOPED_TRACE("wgs84");
    image.WriteGeo(
      "wgs84", corner, corner + QPointF(4096 * 2 * meter, 0.0),
      corner - QPointF(0.0, 512 * meter));
    check(image, meter);
  }
  {
    SCOPED_TRACE("wgs84, rotated");
    image.WriteGeo(
      "wgs84", corner, corner + QPointF(0.0, 4096 * meter),
      corner + QPointF(512 * 2 * meter, 0.0));
    check(image, meter);
  }
}
}  // namespace test
}  // namespace multires_image

#endif  // TILE_SET_ON_DISK_HPP_
