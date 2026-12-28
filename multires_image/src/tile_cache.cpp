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
#include <QMetaObject>
#include <QOpenGLContext>
#include <QThread>
#include <Qt>

// C++ standard libraries
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <exception>
#include <cstdint>
#include <cstdio>
#include <mutex>
#include <utility>

#include <multires_image/tile.hpp>
#include <multires_image/tile_set.hpp>
#include <multires_image/tile_set_layer.hpp>

namespace multires_image
{
namespace
{
/**
 * Makes @p widget's OpenGL context current for as long as it exists.
 *
 * The texture slots are queued calls run from the event loop, not from inside
 * paintGL(), so the canvas's context isn't necessarily current when they run;
 * at startup or during shutdown there may be none at all.
 */
class CanvasContext
{
public:
  explicit CanvasContext(QOpenGLWidget * widget)
  {
    if (widget == nullptr || widget->context() == nullptr || !widget->context()->isValid()) {
      return;
    }
    if (QOpenGLContext::currentContext() != widget->context()) {
      widget->makeCurrent();
      made_current_ = widget;
    }
    current_ = QOpenGLContext::currentContext() == widget->context();
  }

  ~CanvasContext()
  {
    if (made_current_ != nullptr) {
      made_current_->doneCurrent();
    }
  }

  CanvasContext(const CanvasContext &) = delete;
  CanvasContext & operator=(const CanvasContext &) = delete;

  /// Whether the canvas's context is current.
  bool Current() const {return current_;}

private:
  QOpenGLWidget * made_current_ = nullptr;
  bool current_ = false;
};
}  // namespace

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

  m_cacheThread.setPriority(QThread::NormalPriority);
  m_cacheThread.start();

  m_freeThread.setPriority(QThread::LowPriority);
  m_freeThread.start();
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
  const CanvasContext context(m_widget);
  if (!context.Current()) {
    return;
  }
  tile->LoadTexture();
}

void TileCache::DeleteTextureSlot(Tile * tile)
{
  // Deleting a texture also needs its context; without one, Qt can only warn
  // and leave the texture in GPU memory.
  const CanvasContext context(m_widget);
  tile->UnloadTexture();
}

void TileCache::Load(Tile * tile)
{
  m_renderRequestsLock.lock();
  m_renderRequestSetLock.lock();

  try {
    if (m_renderRequestSet.count(tile->TileID()) == 0) {
      m_renderRequests.push(tile);
      m_renderRequestSet[tile->TileID()] = tile;
    }
  } catch (const std::exception & e) {
    std::cout << "An exception occurred queuing a tile to be cached: " << e.what() << std::endl;
  }

  m_renderRequestSetLock.unlock();
  m_renderRequestsLock.unlock();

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

  for (int c = startColumn; c <= endColumn; c++) {
    for (int r = startRow; r <= endRow; r++) {
      Tile * tile = layer->GetTile(c, r);

      m_precacheRequestsLock.lock();
      m_precacheRequestSetLock.lock();

      try {
        if (m_precacheRequestSet.count(tile->TileID()) == 0) {
          m_precacheRequests[layerNum].push(tile);
          m_precacheRequestSet[tile->TileID()] = tile;
        }
      } catch (const std::exception & e) {
        std::cout << "An exception occurred queuing tiles for precaching: " << e.what() <<
          std::endl;
      }

      m_precacheRequestSetLock.unlock();
      m_precacheRequestsLock.unlock();
    }
  }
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

  m_textureLoadedLock.lock();

  try {
    m_textureLoaded[tile->TileID()] = tile;
  } catch (const std::exception & e) {
    std::cout << "An exception occurred loading texture: " << e.what() << std::endl;
  }

  m_textureLoadedLock.unlock();

  QOpenGLWidget * widget = m_widget;
  if (tile->Layer() == m_currentLayer && widget != nullptr) {
    // This is the cache thread, so have the widget's own thread repaint it.
    QMetaObject::invokeMethod(widget, "update", Qt::QueuedConnection);
  }
}

void TileCache::UnloadTexture(Tile * tile)
{
  Q_EMIT SignalDeleteTexture(tile);

  Q_EMIT SignalMemorySize(m_memorySize -= tile->MemorySize());

  m_textureLoadedLock.lock();

  try {
    m_textureLoaded.erase(tile->TileID());
  } catch (const std::exception & e) {
    std::cout << "An exception occurred unloading texture: " << e.what() << std::endl;
  }

  m_textureLoadedLock.unlock();
}

void TileCache::CacheThread::run()
{
  while (!p->m_exit) {
    Tile * tile = nullptr;
    p->m_renderRequestsLock.lock();

    if (!p->m_renderRequests.empty()) {
      tile = p->m_renderRequests.top();
      p->m_renderRequests.pop();
    }

    p->m_renderRequestsLock.unlock();

    if (tile != nullptr) {
      if (!tile->Failed()) {
        if (tile->Layer() == p->m_currentLayer) {
          if (p->IsNear(*tile, p->m_loadRadius)) {
            if (!tile->TextureLoaded()) {
              if (tile->LoadImageToMemory()) {
                p->LoadTexture(tile);
                tile->UnloadImage();
              } else {
                printf("failed to load image\n");
              }
            }
          }
        } else {
          p->m_precacheRequestsLock.lock();
          p->m_precacheRequests[tile->Layer()].push(tile);
          p->m_precacheRequestsLock.unlock();
        }

        p->m_renderRequestSetLock.lock();
        p->m_renderRequestSet.erase(tile->TileID());
        p->m_renderRequestSetLock.unlock();
      } else {
      }
    } else {
      p->m_precacheRequestsLock.lock();

      try {
        const int32_t current_layer = p->m_currentLayer;
        for (uint32_t i = 0; (i < p->m_precacheRequests.size()) && (tile == nullptr); i++) {
          int32_t index = current_layer + i;
          if ((index < (int64_t)p->m_precacheRequests.size()) &&
            (!p->m_precacheRequests[index].empty()))
          {
            tile = p->m_precacheRequests[index].front();
            p->m_precacheRequests[index].pop();
          } else if (i != 0) {
            index = current_layer - i;
            if (index >= 0 && !p->m_precacheRequests[index].empty()) {
              tile = p->m_precacheRequests[index].front();
              p->m_precacheRequests[index].pop();
            }
          }
        }
      } catch (const std::exception & e) {
        std::cout << "An exception occurred precaching texture: " << e.what() << std::endl;
      }

      p->m_precacheRequestsLock.unlock();

      if (tile != nullptr && !tile->Failed() && !tile->TextureLoaded()) {
        if (p->IsNear(*tile, p->m_loadRadius)) {
          if (tile->LoadImageToMemory()) {
            p->LoadTexture(tile);

            tile->UnloadImage();
          } else {
            printf("failed to precache load image\n");
          }
        }

        p->m_precacheRequestSetLock.lock();
        p->m_precacheRequestSet.erase(tile->TileID());
        p->m_precacheRequestSetLock.unlock();
      }
    }

    if (tile == nullptr) {
      // Both queues were empty; sleep until Load() or Precache() adds a tile.
      std::unique_lock<std::mutex> lock(p->m_wakeMutex);
      p->m_wakeCondition.wait(lock, [this] {return p->m_exit || p->m_workQueued;});
      p->m_workQueued = false;
    }
  }
}

void TileCache::FreeThread::run()
{
  while (!p->m_exit) {
    std::map<int64_t, Tile *> * tiles;
    p->m_textureLoadedLock.lock();

    tiles = new std::map<int64_t, Tile *>(p->m_textureLoaded);

    p->m_textureLoadedLock.unlock();

    std::map<int64_t, Tile *>::iterator iter;

    for (iter = tiles->begin(); iter != tiles->end(); ++iter) {
      Tile * tile = iter->second;
      if (!p->IsNear(*tile, p->m_loadRadius + KEEP_MARGIN)) {
        p->m_renderRequestSetLock.lock();
        p->m_renderRequestSet.erase(tile->TileID());
        p->m_renderRequestSetLock.unlock();

        p->m_precacheRequestSetLock.lock();
        p->m_precacheRequestSet.erase(tile->TileID());
        p->m_precacheRequestSetLock.unlock();

        p->UnloadTexture(tile);
      }
    }

    delete tiles;

    std::unique_lock<std::mutex> lock(p->m_wakeMutex);
    p->m_wakeCondition.wait_for(lock, std::chrono::seconds(2), [this] {return p->m_exit.load();});
  }
}
}  // namespace multires_image
