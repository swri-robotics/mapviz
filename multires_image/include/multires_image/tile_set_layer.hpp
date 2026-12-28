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

#ifndef MULTIRES_IMAGE__TILE_SET_LAYER_HPP_
#define MULTIRES_IMAGE__TILE_SET_LAYER_HPP_

// C++ standard libraries
#include <memory>
#include <string>
#include <vector>

#include "swri_transform_util/georeference.h"
#include <multires_image/tile.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace multires_image
{
/// The rows and columns of a layer's tiles, all inclusive.
struct TileRange
{
  int start_row;
  int start_column;
  int end_row;
  int end_column;
  /// How many rows or columns the range reaches from the tile it is centered on.
  int radius;
};

class TileSetLayer
{
public:
  TileSetLayer(
    const swri_transform_util::GeoReference & geo,
    const std::string & path,
    int tileSize, int layer);

  ~TileSetLayer() = default;

  bool Load();
  bool Load(const std::string extension);

  Tile * GetTile(int column, int row) {return m_tiles[column][row].get();}

  void GetTileIndex(const tf2::Vector3 & position, int & row, int & column) const;
  void GetTileIndex(double x, double y, int & row, int & column) const;
  void GetTileRange(
    const tf2::Vector3 & top_left,
    const tf2::Vector3 & bottom_right,
    int & startRow, int & startColumn,
    int & endRow, int & endColumn) const;

  /// The tiles that cover a view centered on (@p x, @p y), which reaches
  /// @p half_width and @p half_height to each side.  The range has at least
  /// @p min_radius rows and columns to each side, as far as the layer goes.
  TileRange TilesInView(
    double x, double y, double half_width, double half_height, int min_radius) const;

  int RowCount() {return m_rows;}
  int ColumnCount() {return m_columns;}

private:
  const swri_transform_util::GeoReference & m_geo;
  const std::string m_path;
  const int m_tileSize;
  const int m_layer;
  const double m_scale;

  bool m_expectTiles;

  int m_columns;
  int m_rows;

  std::vector<std::vector<std::unique_ptr<Tile>>> m_tiles;
};
}  // namespace multires_image

#endif  // MULTIRES_IMAGE__TILE_SET_LAYER_HPP_
