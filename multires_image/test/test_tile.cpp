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
#include <QCoreApplication>
#include <QImage>
#include <QString>
#include <QTemporaryDir>
#include <Qt>

#include <cstdint>
#include <set>
#include <string>

#include <multires_image/tile.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace
{
int64_t TileId(int level, int column, int row)
{
  const tf2::Vector3 corner(0, 0, 0);
  const multires_image::Tile tile("", column, row, level, corner, corner, corner, corner);
  return tile.TileID();
}
}  // namespace

TEST(Tile, IdsStayUniquePastAThousandRowsAndColumns)
{
  // The old ID, 1000000 * level + 1000 * column + row, gave column 1 row 0
  // the same ID as column 0 row 1000 (#1010).
  EXPECT_NE(TileId(0, 1, 0), TileId(0, 0, 1000));
  EXPECT_NE(TileId(1, 0, 0), TileId(0, 1000, 0));

  const int indices[] = {0, 1, 999, 1000, 1001, 2000, 65535};
  std::set<int64_t> ids;
  int tiles = 0;
  for (int level = 0; level < 4; level++) {
    for (int column : indices) {
      for (int row : indices) {
        ids.insert(TileId(level, column, row));
        tiles++;
      }
    }
  }
  EXPECT_EQ(static_cast<size_t>(tiles), ids.size());
}

TEST(Tile, LoadsTheImageAsAPowerOfTwoSquare)
{
  QTemporaryDir dir;
  const QString path = dir.path() + "/tile.png";
  QImage image(100, 60, QImage::Format_RGB32);
  image.fill(Qt::gray);
  ASSERT_TRUE(image.save(path));

  const tf2::Vector3 corner(0, 0, 0);
  multires_image::Tile tile(path.toStdString(), 0, 0, 0, corner, corner, corner, corner);
  ASSERT_TRUE(tile.LoadImageToMemory());
  EXPECT_FALSE(tile.Failed());
  EXPECT_FALSE(tile.TextureLoaded());

  const QImage loaded = tile.Image();
  EXPECT_EQ(128, loaded.width());
  EXPECT_EQ(128, loaded.height());
  EXPECT_EQ(QImage::Format_RGBA8888, loaded.format());
  EXPECT_EQ(128 * 128 * 4, tile.MemorySize());

  // Image() returns a copy, which outlives unloading the tile's own image.
  tile.UnloadImage();
  EXPECT_TRUE(tile.Image().isNull());
  EXPECT_EQ(128, loaded.width());
}

TEST(Tile, FailsWhenTheImageIsMissing)
{
  const tf2::Vector3 corner(0, 0, 0);
  multires_image::Tile tile("/nonexistent/tile.png", 0, 0, 0, corner, corner, corner, corner);
  EXPECT_FALSE(tile.LoadImageToMemory());
  EXPECT_TRUE(tile.Failed());
  // A failed tile stays failed rather than retrying the load.
  EXPECT_FALSE(tile.LoadImageToMemory());
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
