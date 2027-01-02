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

#ifndef MULTIRES_IMAGE__TILE_CACHE_HPP_
#define MULTIRES_IMAGE__TILE_CACHE_HPP_

// QT libraries
#include <QObject>
#include <QThread>
#include <QOpenGLWidget>
#include <QPointer>
#include <QtGlobal>

// C++ standard libraries
#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <queue>
#include <set>
#include <stack>
#include <vector>

#include <multires_image/tile_set.hpp>
#include <multires_image/tile.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace multires_image
{
class TileCache : public QObject
{
  Q_OBJECT

public:
  TileCache(TileSet * tileSet, QOpenGLWidget * widget);
  ~TileCache() override;

  void Load(Tile * tile);
  void Precache(const tf2::Vector3 & position);
  void Precache(double x, double y);

  void SetCurrentLayer(int layer) {m_currentLayer = layer;}

  /// Has the cache load tiles up to @p radius rows and columns from the center of
  /// the view, or a few when that is less, and keep them somewhat farther out.
  void SetVisibleRadius(int radius) {m_loadRadius = std::max(radius, MIN_LOAD_RADIUS);}

  /// Whether @p tile is within @p radius rows and @p radius columns of the
  /// tile under the current position in its layer, or of the nearest tile
  /// when the position is off the image.
  bool IsNear(const Tile & tile, int radius) const;

  void Exit();

public Q_SLOTS:
  void LoadTextureSlot(Tile *);
  void DeleteTextureSlot(Tile *);

Q_SIGNALS:
  void SignalLoadTexture(Tile *);
  void SignalDeleteTexture(Tile *);
  void SignalMemorySize(qint64);

private:
  static constexpr int MIN_LOAD_RADIUS = 3;
  /// How much farther out than tiles are loaded they are kept.
  static constexpr int KEEP_MARGIN = 3;

  TileSet * m_tileSet;
  // Null once the canvas is gone, as it can be while mapviz shuts down.
  QPointer<QOpenGLWidget> m_widget;
  std::atomic<int32_t> m_currentLayer;
  std::atomic<int> m_loadRadius;
  mutable std::mutex m_currentPositionLock;
  tf2::Vector3 m_currentPosition;
  std::atomic<bool> m_exit;
  // Wakes the cache thread when there is work for it, and both threads when
  // the cache exits.
  std::mutex m_wakeMutex;
  std::condition_variable m_wakeCondition;
  bool m_workQueued;
  std::atomic<int64_t> m_memorySize;

  // The tiles to load: those that are being drawn, newest first, and then those
  // that may be drawn soon, in a queue for each layer.  The sets have what is
  // in them, so that nothing is queued twice.
  std::mutex m_requestsMutex;
  std::stack<Tile *> m_renderRequests;
  std::set<int64_t> m_renderRequestSet;
  std::vector<std::queue<Tile *>> m_precacheRequests;
  std::set<int64_t> m_precacheRequestSet;

  std::mutex m_textureLoadedMutex;
  std::map<int64_t, Tile *> m_textureLoaded;

  tf2::Vector3 CurrentPosition() const;
  void PrecacheLayer(int layer, const tf2::Vector3 & position, int size);
  /// Queues a tile to be loaded before it is needed.  Call it with
  /// m_requestsMutex locked.
  void QueuePrecache(Tile * tile);
  /// Takes the next tile to load from the queues, or null if there is none.
  Tile * NextRequest();
  void WakeCacheThread();
  void LoadTexture(Tile * tile);
  void UnloadTexture(Tile * tile);

  class CacheThread : public QThread
  {
public:
    explicit CacheThread(TileCache * parent)
    : p(parent) {}
    virtual void run();

private:
    TileCache * p;
  };
  friend class CacheThread;

  class FreeThread : public QThread
  {
public:
    explicit FreeThread(TileCache * parent)
    : p(parent) {}
    virtual void run();

private:
    TileCache * p;
  };
  friend class FreeThread;

  CacheThread m_cacheThread;
  FreeThread m_freeThread;
};
}  // namespace multires_image

#endif  // MULTIRES_IMAGE__TILE_CACHE_HPP_
