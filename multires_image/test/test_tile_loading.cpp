// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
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
#include <QApplication>
#include <QColor>
#include <QCoreApplication>
#include <QEventLoop>
#include <QFile>
#include <QImage>
#include <QIODevice>
#include <QObject>
#include <QOpenGLFunctions>
#include <QOpenGLFunctions_1_1>
#include <QOpenGLWidget>
#include <QRgb>
#include <QString>
#include <Qt>
#include <QtGlobal>
#include <QTransform>

#include <atomic>
#include <chrono>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <mapviz/canvas_context.hpp>
#include <mapviz/test_support/virtual_display.hpp>
#include <multires_image/multires_view.hpp>
#include <multires_image/tile.hpp>
#include <multires_image/tile_cache.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>
#include <multires_image/tile_view.hpp>

#include "tile_set_on_disk.hpp"

// IWYU pragma: no_include <compare>
// IWYU pragma: no_include <ratio>

namespace
{
using multires_image::Tile;
using multires_image::TileCache;
using multires_image::test::kTileSize;
using multires_image::test::TileSetOnDisk;
using std::chrono_literals::operator""ms;
using std::chrono_literals::operator""s;

/// Rows and columns of tiles in the full-resolution layer.
constexpr int kTiles = 8;
/// Rows and columns of tiles that fit in the canvas.
constexpr int kTilesInView = 3;
constexpr int kCanvasSize = kTilesInView * kTileSize;

/// What Qt has warned about, such as a texture that is freed without its context.
/// Qt can warn from any thread.
std::mutex g_warnings_mutex;
std::vector<std::string> g_warnings;

void CollectWarnings(QtMsgType type, const QMessageLogContext &, const QString & message)
{
  if (type == QtDebugMsg || type == QtInfoMsg) {
    return;
  }
  const std::lock_guard<std::mutex> lock(g_warnings_mutex);
  g_warnings.push_back(message.toStdString());
}

/// Runs the event loop until @p done, or returns false after a while.
bool WaitUntil(const std::function<bool()> & done, std::chrono::seconds timeout = 20s)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!done()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

/// The color of a tile in the full-resolution layer.  Those in the others are gray,
/// except for the one in the coarsest layer, which is white.
QRgb ColorOf(int column, int row)
{
  return qRgb(20 + 30 * column, 20 + 30 * row, 200);
}

const QRgb kGray = QColor(Qt::gray).rgb();
const QRgb kWhite = QColor(Qt::white).rgb();

/// A map canvas that draws a view, with a pixel for each one of the image, and
/// keeps the picture.  It is only repainted when something asks for that.
template<typename ViewT>
class Canvas : public QOpenGLWidget, protected QOpenGLFunctions_1_1
{
public:
  Canvas() {resize(kCanvasSize, kCanvasSize);}

  /// Centers the view on a tile of the full-resolution layer.  It is @p zoom times
  /// as wide as the canvas is at full resolution, with the layer for @p scale.
  void CenterOn(int column, int row, double zoom = 1.0, double scale = 1.0)
  {
    // The image's top left corner is at (1000, 2000); see TileSetOnDisk.
    x_ = 1000.0 + (column + 0.5) * kTileSize;
    y_ = 2000.0 - (row + 0.5) * kTileSize;
    half_size_ = zoom * kCanvasSize / 2.0;
    view->SetView(x_, y_, half_size_, half_size_, scale);
    update();
  }

  /// The color in the picture of a place in a tile of the full-resolution layer,
  /// from (0, 0) at its top left to (1, 1).
  QRgb ColorAt(int column, int row, double x = 0.5, double y = 0.5) const
  {
    const double scale = 2.0 * half_size_ / kCanvasSize;
    const double left = 1000.0 + (column + x) * kTileSize - (x_ - half_size_);
    const double down = (y_ + half_size_) - (2000.0 - (row + y) * kTileSize);
    return picture.pixel(
      static_cast<int>(left / scale), static_cast<int>(down / scale));
  }

  std::unique_ptr<ViewT> view;
  QImage picture;

protected:
  void initializeGL() override {initializeOpenGLFunctions();}

  void paintGL() override
  {
    glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(x_ - half_size_, x_ + half_size_, y_ - half_size_, y_ + half_size_, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    if (view != nullptr) {
      view->Draw();
    }
    QImage pixels(kCanvasSize, kCanvasSize, QImage::Format_RGBA8888);
    glReadPixels(
      0, 0, kCanvasSize, kCanvasSize, GL_RGBA, GL_UNSIGNED_BYTE, pixels.bits());
    // OpenGL starts at the bottom.
    picture = pixels.transformed(QTransform::fromScale(1.0, -1.0));
  }

private:
  double x_ = 0.0;
  double y_ = 0.0;
  double half_size_ = 1.0;
};
}  // namespace

/// Loads tiles into a canvas, for the display in mapviz and for multires_view_node.
template<typename ViewT>
class TileLoadingTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (QApplication::platformName() == "offscreen") {
      GTEST_SKIP() << "OpenGL needs a display.  Install Xvfb to run this.";
    }
    for (int column = 0; column < kTiles; column++) {
      for (int row = 0; row < kTiles; row++) {
        QImage image(kTileSize, kTileSize, QImage::Format_RGB32);
        image.fill(ColorOf(column, row));
        ASSERT_TRUE(image.save(on_disk_.TileFile(0, column, row)));
      }
    }
    QImage coarsest(kTileSize, kTileSize, QImage::Format_RGB32);
    coarsest.fill(Qt::white);
    ASSERT_TRUE(coarsest.save(on_disk_.TileFile(3, 0, 0)));
    tile_set_ = std::make_unique<multires_image::TileSet>(on_disk_.GeoFile());
    ASSERT_TRUE(tile_set_->Load());
    ASSERT_EQ(4, tile_set_->LayerCount());

    {
      const std::lock_guard<std::mutex> lock(g_warnings_mutex);
      g_warnings.clear();
    }
    ASSERT_TRUE(OpenCanvas()) << "There is no OpenGL.";
  }

  void TearDown() override
  {
    CloseView();
    canvas_.reset();
    const std::lock_guard<std::mutex> lock(g_warnings_mutex);
    if (!this->IsSkipped()) {
      for (const std::string & warning : g_warnings) {
        ADD_FAILURE() << "Qt warned: " << warning;
      }
    }
  }

  /// Returns false if there's no OpenGL.
  bool OpenCanvas()
  {
    canvas_ = std::make_unique<Canvas<ViewT>>();
    canvas_->show();
    return WaitUntil(
      [this] {
        return !canvas_->picture.isNull() && mapviz::CanvasContext(canvas_.get()).Current();
      });
  }

  void OpenView() {canvas_->view = std::make_unique<ViewT>(tile_set_.get(), canvas_.get());}

  void CloseView()
  {
    if (canvas_ != nullptr) {
      canvas_->view.reset();
    }
  }

  const TileCache & Cache() {return *canvas_->view->Cache();}

  Tile & GetTile(int column, int row) {return *tile_set_->GetLayer(0)->GetTile(column, row);}

  /// How many tiles have a texture, in every layer.
  int LoadedTiles()
  {
    int loaded = 0;
    for (int i = 0; i < tile_set_->LayerCount(); i++) {
      multires_image::TileSetLayer * layer = tile_set_->GetLayer(i);
      for (int column = 0; column < layer->ColumnCount(); column++) {
        for (int row = 0; row < layer->RowCount(); row++) {
          loaded += layer->GetTile(column, row)->TextureLoaded();
        }
      }
    }
    return loaded;
  }

  /// Waits for the picture to have the tiles around (@p column, @p row).
  bool WaitForTilesAround(int column, int row)
  {
    return WaitUntil(
      [this, column, row] {
        for (int c = column - 1; c <= column + 1; c++) {
          for (int r = row - 1; r <= row + 1; r++) {
            if (canvas_->ColorAt(c, r) != ColorOf(c, r)) {
              return false;
            }
          }
        }
        return true;
      });
  }

  const TileSetOnDisk on_disk_{kTiles * kTileSize, kTiles * kTileSize};
  std::unique_ptr<multires_image::TileSet> tile_set_;
  std::unique_ptr<Canvas<ViewT>> canvas_;
};

using Views = ::testing::Types<multires_image::TileView, mapviz_plugins::MultiresView>;
TYPED_TEST_SUITE(TileLoadingTest, Views);

TYPED_TEST(TileLoadingTest, DrawsTheTilesInView)
{
  // Mark the top left of a tile.
  QImage image(kTileSize, kTileSize, QImage::Format_RGB32);
  image.fill(ColorOf(3, 4));
  for (int x = 0; x < kTileSize / 4; x++) {
    for (int y = 0; y < kTileSize / 4; y++) {
      image.setPixel(x, y, kWhite);
    }
  }
  ASSERT_TRUE(image.save(this->on_disk_.TileFile(0, 3, 4)));

  this->OpenView();
  this->canvas_->CenterOn(3, 4);
  // Nothing else asks for the canvas to be repainted as the tiles arrive.
  EXPECT_TRUE(this->WaitForTilesAround(3, 4));
  EXPECT_EQ(kWhite, this->canvas_->ColorAt(3, 4, 0.1, 0.1));
  EXPECT_EQ(ColorOf(3, 4), this->canvas_->ColorAt(3, 4, 0.9, 0.1));
  EXPECT_EQ(ColorOf(3, 4), this->canvas_->ColorAt(3, 4, 0.1, 0.9));

  // The next tiles are loaded before they're needed.
  EXPECT_TRUE(WaitUntil([this] {return this->GetTile(6, 7).TextureLoaded();}));

  // The layer with half the resolution.
  this->canvas_->CenterOn(3, 4, 3.0, 3.0);
  EXPECT_TRUE(
    WaitUntil([this] {return this->canvas_->ColorAt(3, 4) == kGray;}));
}

TYPED_TEST(TileLoadingTest, FreesTilesFarFromTheView)
{
  std::atomic<qint64> memory{0};
  this->OpenView();
  QObject::connect(
    &this->Cache(), &TileCache::SignalMemorySize, this->canvas_.get(),
    [&memory](qint64 size) {memory = size;});
  // Once nothing more is loaded or freed.
  constexpr qint64 kTileMemory = 4 * kTileSize * kTileSize;
  const auto memory_is_right = [&] {
      return memory == kTileMemory * this->LoadedTiles();
    };

  for (int i = 0; i < 2; i++) {
    SCOPED_TRACE(i);
    this->canvas_->CenterOn(0, 0);
    EXPECT_TRUE(WaitUntil([this] {return this->canvas_->ColorAt(0, 0) == ColorOf(0, 0);}));
    // This one isn't drawn yet.
    EXPECT_TRUE(WaitUntil([this] {return this->GetTile(3, 0).TextureLoaded();}));
    EXPECT_TRUE(WaitUntil([this] {return !this->GetTile(7, 7).TextureLoaded();}));
    EXPECT_TRUE(WaitUntil(memory_is_right));

    this->canvas_->CenterOn(7, 7);
    EXPECT_TRUE(WaitUntil([this] {return this->canvas_->ColorAt(7, 7) == ColorOf(7, 7);}));
    EXPECT_TRUE(
      WaitUntil(
        [this] {
          return !this->GetTile(0, 0).TextureLoaded() && !this->GetTile(3, 0).TextureLoaded();
        }));
    EXPECT_TRUE(WaitUntil(memory_is_right));
    // Those somewhat farther out than the view are kept.
    EXPECT_TRUE(this->GetTile(6, 7).TextureLoaded());
  }
}

TYPED_TEST(TileLoadingTest, FillsAWideView)
{
  this->OpenView();
  for (int i = 0; i < 2; i++) {
    SCOPED_TRACE(i);
    // These are too far from the center to be loaded before they're drawn.
    this->canvas_->CenterOn(7, 7, 6.0);
    EXPECT_TRUE(
      WaitUntil(
        [this] {
          const bool left = this->canvas_->ColorAt(0, 0) == ColorOf(0, 0);
          const bool bottom = this->canvas_->ColorAt(1, 7) == ColorOf(1, 7);
          return left && bottom;
        }));

    this->canvas_->CenterOn(7, 7);
    EXPECT_TRUE(WaitUntil([this] {return !this->GetTile(0, 0).TextureLoaded();}));
  }
}

TYPED_TEST(TileLoadingTest, LoadsTheCoarseLayersFromOutsideTheImage)
{
  this->OpenView();
  this->canvas_->CenterOn(20, 3);
  EXPECT_TRUE(
    WaitUntil(
      [this] {
        const auto * coarsest = this->tile_set_->GetLayer(3)->GetTile(0, 0);
        const auto * nearest = this->tile_set_->GetLayer(2)->GetTile(1, 0);
        return coarsest->TextureLoaded() && nearest->TextureLoaded();
      }));
}

TYPED_TEST(TileLoadingTest, FreesATileAgainThatIsLoadedWhileItIsFreed)
{
  this->OpenView();
  this->canvas_->CenterOn(0, 0);
  ASSERT_TRUE(WaitUntil([this] {return this->GetTile(0, 0).TextureLoaded();}));

  // Hold up the thread that frees tiles right after it has freed this one, until
  // it has been loaded again.
  std::atomic<bool> freed{false};
  std::atomic<bool> go_on{false};
  const auto connection = QObject::connect(
    &this->Cache(), &TileCache::SignalDeleteTexture, &this->Cache(),
    [&](Tile * tile) {
      if (tile == &this->GetTile(0, 0) && !freed) {
        freed = true;
        while (!go_on) {
          std::this_thread::sleep_for(1ms);
        }
      }
    }, Qt::DirectConnection);
  this->canvas_->CenterOn(7, 7);
  EXPECT_TRUE(WaitUntil([&] {return freed.load();}));
  this->canvas_->CenterOn(0, 0);
  EXPECT_TRUE(WaitUntil([this] {return this->GetTile(0, 0).TextureLoaded();}));
  // Let the thread that loaded it finish too.
  EXPECT_TRUE(WaitUntil([this] {return this->canvas_->ColorAt(1, 1) == ColorOf(1, 1);}));
  go_on = true;

  // The cache lost track of it, and so never freed it again.
  this->canvas_->CenterOn(7, 7);
  EXPECT_TRUE(WaitUntil([this] {return !this->GetTile(0, 0).TextureLoaded();}, 10s));
  go_on = true;
  QObject::disconnect(connection);
}

TYPED_TEST(TileLoadingTest, DrawsTheRestWhenATileIsMissingOrDamaged)
{
  ASSERT_TRUE(QFile::remove(this->on_disk_.TileFile(0, 3, 3)));
  QFile damaged(this->on_disk_.TileFile(0, 4, 3));
  ASSERT_TRUE(damaged.open(QIODevice::WriteOnly));
  damaged.write("not an image");
  damaged.close();

  this->OpenView();
  this->canvas_->CenterOn(3, 3);
  EXPECT_TRUE(
    WaitUntil(
      [this] {
        for (const auto & tile : {std::pair(2, 2), std::pair(4, 4), std::pair(3, 2)}) {
          const auto [column, row] = tile;
          if (this->canvas_->ColorAt(column, row) != ColorOf(column, row)) {
            return false;
          }
        }
        for (const int column : {3, 4}) {
          // A coarser layer shows through.
          if (!this->GetTile(column, 3).Failed() || this->canvas_->ColorAt(column, 3) != kGray) {
            return false;
          }
        }
        return true;
      }));
  EXPECT_FALSE(this->GetTile(3, 3).TextureLoaded());
  EXPECT_FALSE(this->GetTile(4, 3).TextureLoaded());
}

TYPED_TEST(TileLoadingTest, ClosesWhileItLoads)
{
  for (int i = 0; i < 30; i++) {
    this->OpenView();
    this->canvas_->CenterOn(i % kTiles, 3);
    // Stop at a different point each time.
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(3 * i);
    WaitUntil([end] {return std::chrono::steady_clock::now() > end;});
    this->CloseView();
    ASSERT_EQ(0, this->LoadedTiles()) << i;
  }
}

TYPED_TEST(TileLoadingTest, OutlivesTheCanvas)
{
  for (int i = 0; i < 15; i++) {
    this->OpenView();
    this->canvas_->CenterOn(i % kTiles, 3);
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(5 * i);
    WaitUntil([end] {return std::chrono::steady_clock::now() > end;});
    // Mapviz can destroy the canvas first while it shuts down.
    std::unique_ptr<TypeParam> view = std::move(this->canvas_->view);
    this->canvas_.reset();
    view->SetView(1500.0, 1500.0, 100.0, 100.0, 1.0);
    WaitUntil([] {return false;}, 0s);
    view.reset();
    this->OpenCanvas();
  }
  // Without the canvas there is no context to free the textures with.
  const std::lock_guard<std::mutex> lock(g_warnings_mutex);
  g_warnings.clear();
}

int main(int argc, char ** argv)
{
  const mapviz::test_support::VirtualDisplay display;
  qInstallMessageHandler(CollectWarnings);
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
