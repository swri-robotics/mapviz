// *****************************************************************************
//
// Copyright (c) 2014-2020, Southwest Research Institute® (SwRI®)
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

#ifndef TILE_MAP__IMAGE_CACHE_HPP_
#define TILE_MAP__IMAGE_CACHE_HPP_

#include <QByteArray>
#include <QCache>
#include <QImage>
#include <QMap>
#include <QMutex>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QObject>
#include <QSemaphore>
#include <QSet>
#include <QString>
#include <QThread>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace tile_map
{
class CacheThread;

/// A tile, which CacheThread loads while the GUI thread waits to draw it.  The
/// image and whether it failed can be used from any thread.  The rest, other
/// than the constant URI and hash, is guarded by ImageCache's
/// unprocessed_mutex_.
class Image
{
public:
  Image(const QString & uri, size_t uri_hash, uint64_t priority = 0);
  ~Image() = default;

  QString Uri() const {return uri_;}
  size_t UriHash() const {return uri_hash_;}

  std::shared_ptr<QImage> GetImage() const;

  void InitializeImage();
  void ClearImage();

  /// Counts a failure to load the image, which fails for good after a few.
  void AddFailure();
  bool Failed() const;

  /// Puts off the next try after a failure that can pass, such as a lost
  /// connection.  The first delay is @p first, and each one after that is twice
  /// the last, up to @p longest.
  void RetryLater(std::chrono::milliseconds first, std::chrono::milliseconds longest);
  /// Whether it is too soon to try again.
  bool WaitingToRetry() const;

  void SetLastRequestedFrame(uint64_t frame) {last_requested_frame_ = frame;}
  uint64_t LastRequestedFrame() const {return last_requested_frame_;}

  void SetPriority(uint64_t priority) {priority_ = priority;}
  uint64_t Priority() const {return priority_;}

  bool Loading() const {return loading_;}
  void SetLoading(bool loading) {loading_ = loading;}

  void SetDecodedImage(std::shared_ptr<QImage> img);

  bool HasPendingData() const {return has_pending_data_;}
  void SetPendingData(const QByteArray & data);
  QByteArray TakePendingData();

  /// Whether to download it even if it is on disk, because what was downloaded
  /// before isn't an image.
  bool SkipDiskCache() const {return skip_disk_cache_;}
  void SetSkipDiskCache(bool skip) {skip_disk_cache_ = skip;}

private:
  QString uri_;
  size_t uri_hash_;
  bool loading_;
  uint64_t last_requested_frame_ = 0;
  uint64_t priority_ = 0;

  QByteArray pending_data_;
  bool has_pending_data_ = false;
  bool skip_disk_cache_ = false;

  // Guards the members below.
  mutable std::mutex mutex_;
  std::shared_ptr<QImage> image_;
  int32_t failures_;
  bool failed_;
  std::chrono::milliseconds retry_delay_{0};
  std::chrono::steady_clock::time_point retry_time_;

  static const int MAXIMUM_FAILURES;
};
typedef std::shared_ptr<Image> ImagePtr;

class ImageCache : public QObject
{
  Q_OBJECT

  /// The unit test fixture checks the bookkeeping maps directly.
  friend class ImageCacheTest;

public:
  explicit ImageCache(
    const QString & cache_dir,
    size_t size = 4096,
    rclcpp::Logger logger = rclcpp::get_logger("tile_map::ImageCache"));
  ~ImageCache() override;

  /// The tile, which is requested if it hasn't loaded yet.  Null once the cache
  /// has given up on it, until Clear().
  ImagePtr GetImage(size_t uri_hash, const QString & uri, int32_t priority = 0);

  void IncrementFrame();

  void SetLogger(rclcpp::Logger logger);

Q_SIGNALS:
  /// Emitted for every tile request that comes back with a network error.
  /// Raised from ProcessReply(), which QNetworkAccessManager invokes on the
  /// thread owning this cache -- the GUI thread -- so an ordinary connection
  /// is direct.  The arguments are passed by value so that this stays correct
  /// if the cache is ever moved to a thread of its own.  They have no API keys;
  /// see HideKeys().
  void RequestFailed(QString url, QString error_string);

public Q_SLOTS:
  void ProcessRequest(QString uri);
  void ProcessReply(QNetworkReply * reply);
  void Clear();

private:
  QNetworkAccessManager network_manager_;

  QString cache_dir_;

  QCache<size_t, ImagePtr> cache_;
  QMap<size_t, ImagePtr> unprocessed_;
  QSet<size_t> failed_;
  QMap<QString, size_t> uri_to_hash_map_;

  // Guards cache_ and failed_.
  QMutex cache_mutex_;
  // Guards unprocessed_ and uri_to_hash_map_.
  QMutex unprocessed_mutex_;
  std::atomic<bool> exit_;

  uint64_t frame_;
  uint64_t tick_;

  CacheThread * cache_thread_;

  QSemaphore network_request_semaphore_;

  /// How long to wait before asking again for a tile that failed in a way that
  /// can pass.  The delay doubles from the first to the longest.
  std::chrono::milliseconds first_retry_delay_{1000};
  std::chrono::milliseconds longest_retry_delay_{60 * 1000};
  /// How long a request can go without receiving anything.  A request that is
  /// never answered would otherwise keep its place in the semaphore.
  int request_timeout_ms_ = 30 * 1000;

  rclcpp::Logger logger_;

  friend class CacheThread;

  static const int MAXIMUM_NETWORK_REQUESTS;
};

class CacheThread : public QThread
{
  Q_OBJECT

public:
  explicit CacheThread(ImageCache * parent);

  void run() override;

  void notify();

Q_SIGNALS:
  void RequestImage(QString);

private:
  ImageCache * image_cache_;
  QSemaphore waiting_semaphore_;

  static const int MAXIMUM_SEQUENTIAL_REQUESTS;
};

typedef std::shared_ptr<ImageCache> ImageCachePtr;
}  // namespace tile_map

#endif  // TILE_MAP__IMAGE_CACHE_HPP_
