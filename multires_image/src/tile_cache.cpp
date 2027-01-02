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

#include <multires_image/tile_cache.hpp>

// QT libraries
#include <QCoreApplication>
#include <QEvent>
#include <QThread>
#include <Qt>

// C++ standard libraries
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <mutex>
#include <utility>

#include <mapviz/canvas_context.hpp>
#include <multires_image/tile.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>

namespace multires_image
{
TileCache::TileCache(TileSet * tileSet, QOpenGLWidget * widget)
: QObject()
  , m_tileSet(tileSet)
  , m_widget(widget)
  // Like the views, which only say when they change layers.
  , m_currentLayer(tileSet->LayerCount() - 1)
  , m_loadRadius(MIN_LOAD_RADIUS)
  , m_currentPosition(0, 0, 0)
  , m_exit(false)
  , m_workQueued(false)
  , m_memorySize(0)
  , m_cacheThread(this)
  , m_freeThread(this)
{
  connect(
    this, SIGNAL(SignalLoadTexture(Tile*)),
    SLOT(LoadTextureSlot(Tile*)), Qt::BlockingQueuedConnection);

  connect(
    this, SIGNAL(SignalDeleteTexture(Tile*)),
    SLOT(DeleteTextureSlot(Tile*)), Qt::BlockingQueuedConnection);

  // The cache thread reads the precache queues as soon as it starts.
  for (int i = 0; i < m_tileSet->LayerCount(); i++) {
    m_precacheRequests.emplace_back(std::queue<Tile *>());
  }

  m_cacheThread.start();
  m_freeThread.start(QThread::LowPriority);
}

TileCache::~TileCache()
{
  Exit();

  // The threads hand textures to this object's thread through blocking queued
  // signals.  Keep delivering those while waiting here, or a thread blocked in
  // an emit and this thread blocked in wait() would wait on each other forever.
  const bool owns_signals = thread() == QThread::currentThread();
  auto join = [this, owns_signals](QThread & worker) {
      while (!worker.wait(10)) {
        if (owns_signals) {
          QCoreApplication::sendPostedEvents(this, QEvent::MetaCall);
        }
      }
    };
  join(m_cacheThread);
  join(m_freeThread);

  // The tiles may be deleted without the context that freeing a texture needs.
  const mapviz::CanvasContext context(m_widget);
  for (const auto & loaded : m_textureLoaded) {
    loaded.second->UnloadTexture();
  }
}

void TileCache::LoadTextureSlot(Tile * tile)
{
  // Nothing will draw a texture loaded while the cache shuts down.
  if (m_exit) {
    return;
  }
  // Without a current context, making the texture dereferenced a null
  // context and crashed mapviz.  The tile stays unloaded and is asked for
  // again the next time it is drawn.
  const mapviz::CanvasContext context(m_widget);
  if (!context.Current()) {
    return;
  }
  // The views always draw the two coarsest layers, below the current one.
  if (tile->LoadTexture() &&
    (tile->Layer() == m_currentLayer || tile->Layer() >= m_tileSet->LayerCount() - 2))
  {
    m_widget->update();
  }
}

void TileCache::DeleteTextureSlot(Tile * tile)
{
  // Deleting a texture also needs its context; without one, Qt can only warn
  // and leave the texture in GPU memory.
  const mapviz::CanvasContext context(m_widget);
  tile->UnloadTexture();
}

void TileCache::Load(Tile * tile)
{
  if (tile->Failed()) {
    return;
  }
  {
    const std::lock_guard<std::mutex> lock(m_requestsMutex);
    if (m_renderRequestSet.insert(tile->TileID()).second) {
      m_renderRequests.push(tile);
    }
  }
  WakeCacheThread();
}

void TileCache::Precache(double x, double y)
{
  tf2::Vector3 point(x, y, 0);
  Precache(point);
}

void TileCache::Precache(const tf2::Vector3 & position)
{
  {
    std::lock_guard<std::mutex> lock(m_currentPositionLock);
    m_currentPosition = position;
  }

  int sizes[] = {3, 2, 2, 1, 1, 1};

  const int32_t current_layer = m_currentLayer;
  PrecacheLayer(current_layer, position, sizes[0]);

  for (int i = 1; i <= 5; i++) {
    int layer = current_layer + i;
    if (layer < m_tileSet->LayerCount()) {
      PrecacheLayer(layer, position, sizes[i]);
    }

    layer = current_layer - i;
    if (layer >= 0) {
      PrecacheLayer(layer, position, sizes[i]);
    }
  }

  WakeCacheThread();
}

tf2::Vector3 TileCache::CurrentPosition() const
{
  std::lock_guard<std::mutex> lock(m_currentPositionLock);
  return m_currentPosition;
}

bool TileCache::IsNear(const Tile & tile, int radius) const
{
  TileSetLayer * layer = m_tileSet->GetLayer(tile.Layer());
  int row, column;
  layer->GetTileIndex(CurrentPosition(), row, column);
  // The views clamp the tiles they draw to the layer, so measure from the
  // nearest tile when the position is off the edge of the image.
  row = std::clamp(row, 0, layer->RowCount() - 1);
  column = std::clamp(column, 0, layer->ColumnCount() - 1);
  return std::abs(tile.Row() - row) <= radius && std::abs(tile.Column() - column) <= radius;
}

void TileCache::PrecacheLayer(int layerNum, const tf2::Vector3 & position, int size)
{
  TileSetLayer * layer = m_tileSet->GetLayer(layerNum);

  int row, column;
  layer->GetTileIndex(position, row, column);

  int startRow = std::max(0, row - size);
  int endRow = std::min(layer->RowCount() - 1, row + size);
  int startColumn = std::max(0, column - size);
  int endColumn = std::min(layer->ColumnCount() - 1, column + size);

  const std::lock_guard<std::mutex> lock(m_requestsMutex);
  for (int c = startColumn; c <= endColumn; c++) {
    for (int r = startRow; r <= endRow; r++) {
      QueuePrecache(layer->GetTile(c, r));
    }
  }
}

void TileCache::QueuePrecache(Tile * tile)
{
  if (!tile->TextureLoaded() && !tile->Failed() &&
    m_precacheRequestSet.insert(tile->TileID()).second)
  {
    m_precacheRequests[tile->Layer()].push(tile);
  }
}

Tile * TileCache::NextRequest()
{
  const std::lock_guard<std::mutex> lock(m_requestsMutex);
  const int current_layer = m_currentLayer;
  while (!m_renderRequests.empty()) {
    Tile * tile = m_renderRequests.top();
    m_renderRequests.pop();
    m_renderRequestSet.erase(tile->TileID());
    if (tile->Layer() == current_layer) {
      return tile;
    }
    // The current layer comes first.
    QueuePrecache(tile);
  }

  // The layers closest to the current one come first.
  const int layers = static_cast<int>(m_precacheRequests.size());
  for (int i = 0; i < layers; i++) {
    for (const int layer : {current_layer + i, current_layer - i}) {
      if (layer >= 0 && layer < layers && !m_precacheRequests[layer].empty()) {
        Tile * tile = m_precacheRequests[layer].front();
        m_precacheRequests[layer].pop();
        m_precacheRequestSet.erase(tile->TileID());
        return tile;
      }
    }
  }
  return nullptr;
}

void TileCache::Exit()
{
  {
    std::lock_guard<std::mutex> lock(m_wakeMutex);
    m_exit = true;
  }
  m_wakeCondition.notify_all();
}

void TileCache::WakeCacheThread()
{
  {
    std::lock_guard<std::mutex> lock(m_wakeMutex);
    m_workQueued = true;
  }
  m_wakeCondition.notify_all();
}

void TileCache::LoadTexture(Tile * tile)
{
  Q_EMIT SignalLoadTexture(tile);
  // The slot makes no texture while the cache exits or the canvas has no
  // context; count only one it made.
  if (!tile->TextureLoaded()) {
    return;
  }

  Q_EMIT SignalMemorySize(m_memorySize += tile->MemorySize());

  const std::lock_guard<std::mutex> lock(m_textureLoadedMutex);
  m_textureLoaded[tile->TileID()] = tile;
}

void TileCache::UnloadTexture(Tile * tile)
{
  {
    // First, because once its texture is freed, the cache thread can load the
    // tile again.  Removing it after that would mean it's never freed again.
    const std::lock_guard<std::mutex> lock(m_textureLoadedMutex);
    m_textureLoaded.erase(tile->TileID());
  }
  const int size = tile->MemorySize();
  Q_EMIT SignalDeleteTexture(tile);
  Q_EMIT SignalMemorySize(m_memorySize -= size);
}

void TileCache::CacheThread::run()
{
  while (!p->m_exit) {
    Tile * tile = p->NextRequest();
    if (tile == nullptr) {
      // The queues were empty; sleep until Load() or Precache() adds a tile.
      std::unique_lock<std::mutex> lock(p->m_wakeMutex);
      p->m_wakeCondition.wait(lock, [this] {return p->m_exit || p->m_workQueued;});
      p->m_workQueued = false;
      continue;
    }

    if (tile->Failed() || tile->TextureLoaded() || !p->IsNear(*tile, p->m_loadRadius)) {
      continue;
    }
    if (tile->LoadImageToMemory()) {
      p->LoadTexture(tile);
      tile->UnloadImage();
    } else {
      printf("failed to load image\n");
    }
  }
}

void TileCache::FreeThread::run()
{
  while (!p->m_exit) {
    std::map<int64_t, Tile *> tiles;
    {
      const std::lock_guard<std::mutex> lock(p->m_textureLoadedMutex);
      tiles = p->m_textureLoaded;
    }
    for (const auto & loaded : tiles) {
      if (!p->IsNear(*loaded.second, p->m_loadRadius + KEEP_MARGIN)) {
        p->UnloadTexture(loaded.second);
      }
    }

    std::unique_lock<std::mutex> lock(p->m_wakeMutex);
    p->m_wakeCondition.wait_for(lock, std::chrono::seconds(2), [this] {return p->m_exit.load();});
  }
}
}  // namespace multires_image
