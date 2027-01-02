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
#include <QBuffer>
#include <QByteArray>
#include <QCoreApplication>
#include <QDir>
#include <QImage>
#include <QIODevice>
#include <QMap>
#include <QMutexLocker>
#include <QObject>
#include <QString>
#include <QTemporaryDir>
#include <Qt>

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <functional>
#include <initializer_list>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tile_map/image_cache.hpp>
#include "test_server.hpp"  // NOLINT(build/include_subdir)

namespace
{
/// A 4 by 4 PNG.
QByteArray Png()
{
  QImage image(4, 4, QImage::Format_RGB32);
  image.fill(Qt::green);
  QByteArray png;
  QBuffer buffer(&png);
  buffer.open(QIODevice::WriteOnly);
  image.save(&buffer, "PNG");
  return png;
}

/// A server with a tile at /tile.png, and nothing else.
class TileServer : public TestServer
{
public:
  TileServer() {Serve("/tile.png", Png());}
};

std::mutex g_log_mutex;
std::vector<std::string> g_log;

/// Keeps what is logged, from any thread.
void KeepLog(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char * format, va_list * args)
{
  char message[1024];
  vsnprintf(message, sizeof(message), format, *args);
  std::lock_guard<std::mutex> lock(g_log_mutex);
  g_log.push_back(message);
}
}  // namespace

namespace tile_map
{
class ImageCacheTest : public ::testing::Test
{
protected:
  ImageCacheTest()
  : cache_(cache_dir_.path()) {}

  /// Requests the tile until it has loaded, as the map does every frame.
  ::testing::AssertionResult Loads(const QString & uri)
  {
    const size_t hash = std::hash<std::string>{}(uri.toStdString());
    ImagePtr image;
    const bool loaded = WaitFor(
      [&]() {
        image = cache_.GetImage(hash, uri);
        return image && image->GetImage() && !image->GetImage()->isNull();
      });
    if (!loaded) {
      return ::testing::AssertionFailure() << uri.toStdString() << " didn't load";
    }
    return ::testing::AssertionSuccess();
  }

  /// Requests the tile once.  Returns null if the cache has given up on it.
  ImagePtr Request(const QString & uri)
  {
    return cache_.GetImage(std::hash<std::string>{}(uri.toStdString()), uri);
  }

  void SetRetryDelays(std::chrono::milliseconds first, std::chrono::milliseconds longest)
  {
    cache_.first_retry_delay_ = first;
    cache_.longest_retry_delay_ = longest;
  }

  void SetRequestTimeout(int timeout_ms) {cache_.request_timeout_ms_ = timeout_ms;}

  /// Whether the cache is still tracking a request.
  bool Tracking()
  {
    QMutexLocker lock(&cache_.unprocessed_mutex_);
    return !cache_.unprocessed_.isEmpty() || !cache_.uri_to_hash_map_.isEmpty();
  }

  QTemporaryDir cache_dir_;
  ImageCache cache_;
};
}  // namespace tile_map

using tile_map::ImageCacheTest;

TEST(ImageTest, CanBeReadWhileItIsSet)
{
  // The cache thread sets the image while the GUI thread checks for it.  Without
  // a lock, copying the pointer as it was replaced corrupted its use count
  // (#1238), which crashes here.
  tile_map::Image image("test", 1);
  std::atomic<bool> done = false;
  std::thread cache_thread(
    [&]() {
      for (int i = 0; i < 20000; i++) {
        image.SetDecodedImage(std::make_shared<QImage>(4, 4, QImage::Format_RGB32));
        image.AddFailure();
      }
      done = true;
    });
  while (!done) {
    const std::shared_ptr<QImage> pixels = image.GetImage();
    if (pixels && pixels->width() != 4) {
      ADD_FAILURE() << "Read an image that is " << pixels->width() << " wide";
      break;
    }
    image.Failed();
  }
  cache_thread.join();

  ASSERT_NE(nullptr, image.GetImage());
  EXPECT_TRUE(image.Failed());
}

TEST_F(ImageCacheTest, ForgetsALocalTileOnceItLoads)
{
  QTemporaryDir dir;
  const QString path = dir.path() + "/tile.png";
  ASSERT_TRUE(QImage::fromData(Png()).save(path));

  ASSERT_TRUE(Loads("file://" + path));
  // The request used to stay in uri_to_hash_map_, which was searched for the
  // file path the URI had been rewritten to (#1022).
  EXPECT_FALSE(Tracking());
}

TEST_F(ImageCacheTest, LoadsALocalTileWithAnEscapedPath)
{
  // The path was used as written, so an escaped one wasn't found (#1249).
  const QTemporaryDir dir;
  const QString folder = dir.path() + "/my tiles \u00e9";
  ASSERT_TRUE(QDir().mkpath(folder));
  ASSERT_TRUE(QImage::fromData(Png()).save(folder + "/tile.png"));
  EXPECT_TRUE(Loads("file://" + dir.path() + "/my%20tiles%20%C3%A9/tile.png"));
  EXPECT_TRUE(Loads("file://" + folder + "/tile.png"));
}

TEST_F(ImageCacheTest, LoadsALocalTileWithAPathThatOnlyLooksEscaped)
{
  // These mean something else in a URL, but are fine in the name of a file.
  const QTemporaryDir dir;
  for (const QString name : {"100%", "a%20b", "c#1", "what?", "50% off#2?"}) {
    SCOPED_TRACE(name.toStdString());
    const QString folder = dir.path() + "/" + name;
    ASSERT_TRUE(QDir().mkpath(folder));
    ASSERT_TRUE(QImage::fromData(Png()).save(folder + "/tile.png"));
    EXPECT_TRUE(Loads("file://" + folder + "/tile.png"));
  }

  // The file named as written goes before the one it would be when decoded.
  ASSERT_TRUE(QDir().mkpath(dir.path() + "/a b"));
  ASSERT_TRUE(QImage(8, 8, QImage::Format_RGB32).save(dir.path() + "/a b/tile.png"));
  const QString uri = "file://" + dir.path() + "/a%20b/tile.png";
  ASSERT_TRUE(Loads(uri));
  const size_t hash = std::hash<std::string>{}(uri.toStdString());
  EXPECT_EQ(4, cache_.GetImage(hash, uri)->GetImage()->width());
}

TEST_F(ImageCacheTest, ResetRetriesTilesThatFailed)
{
  QTemporaryDir dir;
  const QString path = dir.path() + "/tile.png";
  const QString uri = "file://" + path;
  const size_t hash = std::hash<std::string>{}(uri.toStdString());

  // The file doesn't exist yet, so the tile fails until the cache gives up on
  // it and stops returning it.
  ASSERT_TRUE(WaitFor([&]() {return !cache_.GetImage(hash, uri);}));

  // Resetting the cache used to keep the failure, so the tile was never
  // requested again (#1022).
  ASSERT_TRUE(QImage::fromData(Png()).save(path));
  cache_.Clear();
  EXPECT_TRUE(Loads(uri));
}

TEST_F(ImageCacheTest, LoadsARedirectedTile)
{
  // A redirected reply's url() is where it was redirected to, so the tile it
  // was for wasn't found and stayed loading forever (#1022).
  TileServer server;
  server.Redirect("/old.png", "/tile.png");
  EXPECT_TRUE(Loads(server.Url("/old.png")));
  EXPECT_FALSE(Tracking());
}

TEST_F(ImageCacheTest, LoadsATile)
{
  TileServer server;
  EXPECT_TRUE(Loads(server.Url("/tile.png")));
  EXPECT_FALSE(Tracking());
}

TEST(ImageTest, WaitsLongerAfterEachFailure)
{
  using std::chrono::milliseconds;
  const auto wait = [](tile_map::Image & image) {
      const auto start = std::chrono::steady_clock::now();
      while (image.WaitingToRetry()) {
        std::this_thread::sleep_for(milliseconds(1));
      }
      return std::chrono::steady_clock::now() - start;
    };
  tile_map::Image image("test", 1);
  EXPECT_FALSE(image.WaitingToRetry());
  for (const int expected_ms : {20, 40, 50, 50}) {
    image.RetryLater(milliseconds(20), milliseconds(50));
    // Some of the delay can pass before it is measured.
    EXPECT_GT(wait(image), milliseconds(expected_ms - 10));
  }
  // However often it happens, it isn't given up on.
  for (int i = 0; i < 100; i++) {
    image.RetryLater(milliseconds(1), milliseconds(50));
  }
  EXPECT_FALSE(image.Failed());
}

TEST_F(ImageCacheTest, LoadsATileOnceTheServerRecovers)
{
  // A tile failed for good after 6 tries, which took less than a second, so a
  // short outage left holes in the map (#1361).
  SetRetryDelays(std::chrono::milliseconds(1), std::chrono::milliseconds(10));
  TileServer server;
  server.AnswerNext(20, Answer::Busy);
  EXPECT_TRUE(Loads(server.Url("/tile.png")));
  EXPECT_EQ(21, server.Requests());
  EXPECT_FALSE(Tracking());
}

TEST_F(ImageCacheTest, WaitsBeforeAskingABusyServerAgain)
{
  // It was asked again on the next frame (#1361).
  SetRetryDelays(std::chrono::hours(1), std::chrono::hours(1));
  TileServer server;
  server.AnswerNext(1, Answer::Busy);
  const QString uri = server.Url("/tile.png");
  ASSERT_TRUE(WaitFor([&]() {return Request(uri) && server.Requests() == 1 && !Tracking();}));
  for (int i = 0; i < 20; i++) {
    // It hasn't been given up on, so what draws it keeps asking.
    EXPECT_NE(nullptr, Request(uri));
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(1, server.Requests());

  // A reset doesn't wait.
  cache_.Clear();
  EXPECT_TRUE(Loads(uri));
}

TEST_F(ImageCacheTest, GivesUpOnATileThatDoesNotExist)
{
  TileServer server;
  const QString uri = server.Url("/missing.png");
  ASSERT_TRUE(WaitFor([&]() {return !Request(uri);}));
  const int requests = server.Requests();
  EXPECT_EQ(nullptr, Request(uri));
  EXPECT_EQ(requests, server.Requests());
}

TEST_F(ImageCacheTest, LoadsTilesAfterRequestsThatAreNeverAnswered)
{
  // Each of these kept one of the 6 places for requests, so after 6 of them no
  // other tile was requested again (#1362).
  SetRequestTimeout(200);
  SetRetryDelays(std::chrono::hours(1), std::chrono::hours(1));
  std::set<std::string> errors;
  QObject::connect(
    &cache_, &tile_map::ImageCache::RequestFailed, &cache_,
    [&errors](const QString &, const QString & error) {errors.insert(error.toStdString());});

  TileServer server;
  server.AnswerNext(6, Answer::Stall);
  ASSERT_TRUE(
    WaitFor(
      [&]() {
        for (int i = 0; i < 6; i++) {
          Request(server.Url(QString("/%1.png").arg(i)));
        }
        return server.Requests() == 6;
      }));
  EXPECT_TRUE(Loads(server.Url("/tile.png")));
  EXPECT_EQ(std::set<std::string>{"Operation timed out"}, errors);
}

TEST_F(ImageCacheTest, LoadsATileAfterTheConnectionClosesPartway)
{
  SetRetryDelays(std::chrono::milliseconds(1), std::chrono::milliseconds(10));
  TileServer server;
  // More often than it tries a tile that doesn't exist.
  server.AnswerNext(20, Answer::CutShort);
  EXPECT_TRUE(Loads(server.Url("/tile.png")));
  EXPECT_EQ(21, server.Requests());
  EXPECT_FALSE(Tracking());
}

TEST_F(ImageCacheTest, LoadsATileAfterTheServerStopsPartway)
{
  SetRequestTimeout(100);
  SetRetryDelays(std::chrono::milliseconds(1), std::chrono::milliseconds(10));
  TileServer server;
  server.AnswerNext(2, Answer::StallPartway);
  EXPECT_TRUE(Loads(server.Url("/tile.png")));
  EXPECT_EQ(3, server.Requests());
  EXPECT_FALSE(Tracking());
}

TEST_F(ImageCacheTest, DownloadsATileAgainThatIsNotAnImage)
{
  // Nothing says that part of it is missing, so it goes in the disk cache.  The
  // tile was then read from there each time it was tried again, and also after
  // mapviz restarted.
  SetRetryDelays(std::chrono::milliseconds(1), std::chrono::milliseconds(10));
  TileServer server;
  server.Redirect("/old.png", "/tile.png");
  for (const char * path : {"/tile.png", "/old.png"}) {
    SCOPED_TRACE(path);
    cache_.Clear();
    server.AnswerNext(4, Answer::CutShortWithoutLength);
    EXPECT_TRUE(Loads(server.Url(path)));
    EXPECT_FALSE(Tracking());
  }
}

TEST_F(ImageCacheTest, WaitsBeforeDownloadingATileAgainThatIsNotAnImage)
{
  SetRetryDelays(std::chrono::hours(1), std::chrono::hours(1));
  TileServer server;
  server.AnswerNext(1, Answer::CutShortWithoutLength);
  const QString uri = server.Url("/tile.png");
  ASSERT_TRUE(WaitFor([&]() {return Request(uri) && server.Requests() == 1 && !Tracking();}));
  for (int i = 0; i < 20; i++) {
    EXPECT_NE(nullptr, Request(uri));
    QCoreApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_EQ(1, server.Requests());
}

TEST_F(ImageCacheTest, GivesUpOnATileThatIsNeverAnImage)
{
  // As from a server that answers with a web page instead of an error.
  SetRetryDelays(std::chrono::milliseconds(1), std::chrono::milliseconds(10));
  TileServer server;
  server.Serve("/page.png", "<html></html>");
  const QString uri = server.Url("/page.png");
  ASSERT_TRUE(WaitFor([&]() {return !Request(uri);}));
  EXPECT_EQ(6, server.Requests());
}

TEST_F(ImageCacheTest, DoesNotLogApiKeys)
{
  TileServer server;
  // The server doesn't have this tile, and Qt's error repeats the whole URL.
  const QString uri = server.Url("/missing.png?key=secret");
  const size_t hash = std::hash<std::string>{}(uri.toStdString());

  std::vector<std::string> reported;
  QObject::connect(
    &cache_, &tile_map::ImageCache::RequestFailed, &cache_,
    [&reported](const QString & url, const QString & error) {
      reported.push_back(url.toStdString() + " " + error.toStdString());
    });

  {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_log.clear();
  }
  const rcutils_logging_output_handler_t original = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(KeepLog);
  // The error is logged at most once a second, so keep asking until it is.
  EXPECT_TRUE(
    WaitFor(
      [&]() {
        if (!cache_.GetImage(hash, uri)) {
          cache_.Clear();
        }
        std::lock_guard<std::mutex> lock(g_log_mutex);
        return !g_log.empty();
      }));
  rcutils_logging_set_output_handler(original);

  EXPECT_FALSE(reported.empty());
  for (const std::string & failure : reported) {
    EXPECT_EQ(std::string::npos, failure.find("secret")) << failure;
  }

  std::lock_guard<std::mutex> lock(g_log_mutex);
  EXPECT_FALSE(g_log.empty());
  for (const std::string & message : g_log) {
    EXPECT_NE(std::string::npos, message.find("/missing.png?key=...")) << message;
    EXPECT_EQ(std::string::npos, message.find("secret")) << message;
  }
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
