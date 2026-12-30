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

#include <gtest/gtest.h>
#include <QByteArray>
#include <QCoreApplication>
#include <QDeadlineTimer>
#include <QEventLoop>
#include <QFile>
#include <QIODevice>
#include <QImage>
#include <QNetworkAccessManager>
#include <QObject>
#include <QSize>
#include <QString>
#include <QTemporaryDir>
#include <QUrl>
#include <Qt>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include <tile_map/bing_source.hpp>
#include <tile_map/carto_source.hpp>
#include <tile_map/stadia_source.hpp>
#include <tile_map/tile_source.hpp>
#include <tile_map/wmts_source.hpp>

using tile_map::BingSource;
using tile_map::WmtsSource;

namespace
{
/// GenerateQuadKey() is protected.
class TestBingSource : public BingSource
{
public:
  TestBingSource()
  : BingSource("test")
  {
    QObject::connect(
      this, &TileSource::ErrorMessage,
      [this](const std::string & error) {errors_.push_back(error);});
    QObject::connect(
      &network_manager_, &QNetworkAccessManager::finished,
      [this]() {
        replies_++;
        if (clear_key_when_ready_ && IsReady()) {
          SetApiKey("");
        }
      });
  }

  using BingSource::GenerateQuadKey;
  using BingSource::HandleMetadata;

  /// Where SetApiKey() fetches the imagery metadata from.
  void SetMetadataUrl(const QString & url) {base_url_ = url;}

  /// The error messages emitted so far.
  const std::vector<std::string> & Errors() const {return errors_;}

  /// Has the key cleared as soon as its metadata has been handled, while the
  /// logo is still on its way.
  void ClearKeyWhenReady() {clear_key_when_ready_ = true;}

  /// Runs the event loop until @p replies more have been handled, or five
  /// seconds pass.
  bool WaitForReplies(int replies)
  {
    const int target = replies_ + replies;
    QDeadlineTimer deadline(5000);
    while (replies_ < target && !deadline.hasExpired()) {
      QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
    }
    return replies_ >= target;
  }

private:
  int replies_ = 0;
  bool clear_key_when_ready_ = false;
  std::vector<std::string> errors_;
};

/// HandleServiceInfo() is protected.
class TestWmtsSource : public WmtsSource
{
public:
  explicit TestWmtsSource(int32_t max_zoom)
  : WmtsSource("test", "https://example.com/arcgis/rest/services/X/MapServer/tile/{level}/{y}/{x}",
      false, max_zoom) {}

  using WmtsSource::HandleServiceInfo;
};

/// An ArcGIS MapServer description in the shape USGSImageryOnly returns:
/// `levels` web-mercator levels (24 for USGS), with the extra fields given by
/// `limits`.
QByteArray ArcGisServiceInfo(const std::string & limits, int levels = 24)
{
  std::string lods;
  for (int level = 0; level < levels; ++level) {
    // Scales as the service prints them, rounded to six decimals.
    const double scale = std::round(591657527.591555 / std::pow(2.0, level) * 1e6) / 1e6;
    lods += (level ? "," : "") + std::string("{\"level\":") + std::to_string(level) +
      ",\"resolution\":1,\"scale\":" + std::to_string(scale) + "}";
  }
  return QByteArray::fromStdString(
    "{\"currentVersion\":10.81," + limits +
    "\"tileInfo\":{\"rows\":256,\"cols\":256,\"lods\":[" + lods + "]}}");
}

/// An Imagery Metadata response in the shape Bing returns, with two providers:
/// one worldwide at every zoom, and one covering part of Texas up close.
std::string BingMetadata(const std::string & brand_logo_uri)
{
  return
    "{\"statusCode\": 200,"
    " \"brandLogoUri\": \"" + brand_logo_uri + "\","
    " \"resourceSets\": [{\"resources\": [{"
    "  \"imageUrl\": \"https://ecn.{subdomain}.tiles.virtualearth.net/tiles/a{quadkey}.jpeg\","
    "  \"imageUrlSubdomains\": [\"t0\", \"t1\"],"
    "  \"imageryProviders\": ["
    "   {\"attribution\": \"© 2026 Microsoft Corporation\","
    "    \"coverageAreas\": [{\"bbox\": [-90, -180, 90, 180], \"zoomMin\": 1, \"zoomMax\": 21}]},"
    "   {\"attribution\": \"© 2026 Maxar\","
    "    \"coverageAreas\": ["
    "     {\"bbox\": [29, -99, 30, -98], \"zoomMin\": 14, \"zoomMax\": 21},"
    "     {\"bbox\": [29.5, -98.6, 29.6, -98.4], \"zoomMin\": 10, \"zoomMax\": 21}]}"
    "  ]"
    " }]}]}";
}

tile_map::ViewBounds View(int32_t level, double south, double west, double north, double east)
{
  tile_map::ViewBounds view;
  view.level = level;
  view.south = south;
  view.west = west;
  view.north = north;
  view.east = east;
  return view;
}

WmtsSource Wmts(const QString & base_url)
{
  return WmtsSource("test", base_url, true, 20);
}
}  // namespace

TEST(WmtsSource, SubstitutesTileCoordinates)
{
  EXPECT_EQ(
    "https://tiles.example.com/5/10/20.png",
    Wmts("https://tiles.example.com/{level}/{x}/{y}.png").GenerateTileUrl(5, 10, 20));
}

TEST(WmtsSource, AcceptsZAsLevel)
{
  // Most tile servers document the zoom level as {z}.
  EXPECT_EQ(
    "http://localhost/tiles/7/1/2.png",
    Wmts("http://localhost/tiles/{z}/{x}/{y}.png").GenerateTileUrl(7, 1, 2));
}

TEST(WmtsSource, HandlesLargeCoordinates)
{
  // Level 20 has more than a million tiles along each edge.
  EXPECT_EQ(
    "http://localhost/20/1048575/524288.png",
    Wmts("http://localhost/{level}/{x}/{y}.png").GenerateTileUrl(20, 1048575, 524288));
}

TEST(WmtsSource, ValidatesBaseUrl)
{
  EXPECT_TRUE(WmtsSource::ValidateBaseUrl("http://localhost/{level}/{x}/{y}.png").isEmpty());
  EXPECT_TRUE(WmtsSource::ValidateBaseUrl("http://localhost/{z}/{x}/{y}.png").isEmpty());

  // Without a placeholder every tile resolves to the same image (#909).
  EXPECT_TRUE(WmtsSource::ValidateBaseUrl("http://localhost/{x}/{y}.png").contains("{level}"));
  EXPECT_TRUE(WmtsSource::ValidateBaseUrl("http://localhost/{z}/{y}.png").contains("{x}"));
  EXPECT_TRUE(WmtsSource::ValidateBaseUrl("http://localhost/{z}/{x}.png").contains("{y}"));
  EXPECT_FALSE(WmtsSource::ValidateBaseUrl("http://localhost/tile.png").isEmpty());
  EXPECT_FALSE(WmtsSource::ValidateBaseUrl("").isEmpty());
  EXPECT_FALSE(WmtsSource::ValidateBaseUrl("   ").isEmpty());
}

TEST(WmtsSource, HashesEveryTileDifferently)
{
  // The hash keys the image cache, so a collision shows one tile's image in
  // another tile's place.
  WmtsSource source = Wmts("http://localhost/{level}/{x}/{y}.png");
  std::set<size_t> hashes;
  size_t tiles = 0;
  for (int32_t level = 1; level <= 4; level++) {
    for (int64_t x = 0; x < (int64_t{1} << level); x++) {
      for (int64_t y = 0; y < (int64_t{1} << level); y++) {
        hashes.insert(source.GenerateTileHash(level, x, y));
        tiles++;
      }
    }
  }
  EXPECT_EQ(tiles, hashes.size());
}

TEST(WmtsSource, HashDependsOnTheSource)
{
  // Switching sources must not reuse the previous source's cached tiles.
  EXPECT_NE(
    Wmts("http://a.example.com/{level}/{x}/{y}.png").GenerateTileHash(3, 1, 2),
    Wmts("http://b.example.com/{level}/{x}/{y}.png").GenerateTileHash(3, 1, 2));
}

TEST(BingSource, GeneratesPublishedQuadKeys)
{
  TestBingSource source;

  // The worked example from Microsoft's "Bing Maps Tile System" article:
  // tile X 3, Y 5 at level 3 is quadkey "213".
  EXPECT_EQ("213", source.GenerateQuadKey(3, 3, 5));

  // One digit per level; each digit is (x bit) + 2 * (y bit).
  EXPECT_EQ("", source.GenerateQuadKey(0, 0, 0));
  EXPECT_EQ("0", source.GenerateQuadKey(1, 0, 0));
  EXPECT_EQ("1", source.GenerateQuadKey(1, 1, 0));
  EXPECT_EQ("2", source.GenerateQuadKey(1, 0, 1));
  EXPECT_EQ("3", source.GenerateQuadKey(1, 1, 1));
  EXPECT_EQ("0000", source.GenerateQuadKey(4, 0, 0));
  EXPECT_EQ("3333", source.GenerateQuadKey(4, 15, 15));
}

TEST(WmtsSource, HasNoAttributionUnlessGivenOne)
{
  WmtsSource source = Wmts("http://localhost/{level}/{x}/{y}.png");
  EXPECT_EQ("", source.GetAttribution(tile_map::ViewBounds()));
  EXPECT_TRUE(source.GetAttributionLogo().isNull());

  source.SetAttribution("© Example");
  EXPECT_EQ("© Example", source.GetAttribution(tile_map::ViewBounds()));
}

TEST(TileSource, ApiKeyChangesTheTileRevision)
{
  // A view keeps the URL each tile was made with, so a new key has to tell it
  // to make them again.
  tile_map::CartoSource carto("carto", "https://example.com/{level}/{x}/{y}.png", false, 19);
  tile_map::StadiaSource stadia("stadia", "https://example.com/{level}/{x}/{y}.png", false, 19);
  for (tile_map::TileSource * source : std::vector<tile_map::TileSource *>{&carto, &stadia}) {
    const uint64_t revision = source->TileRevision();
    const QString url = source->GenerateTileUrl(5, 6, 7);
    if (source == &carto) {
      carto.SetApiKey("new-key");
    } else {
      stadia.SetApiKey("new-key");
    }
    EXPECT_NE(revision, source->TileRevision()) << source->GetName().toStdString();
    EXPECT_NE(url, source->GenerateTileUrl(5, 6, 7)) << source->GetName().toStdString();
  }

  // Saving the same key again changes nothing.
  const uint64_t revision = carto.TileRevision();
  carto.SetApiKey(" new-key ");
  EXPECT_EQ(revision, carto.TileRevision());
}

TEST(TileSource, BaseUrlChangesTheTileRevision)
{
  WmtsSource source = Wmts("https://example.com/{level}/{x}/{y}.png");
  const uint64_t revision = source.TileRevision();
  source.SetBaseUrl("https://example.org/{level}/{x}/{y}.png");
  EXPECT_NE(revision, source.TileRevision());
}

TEST(BingSource, WaitsForMetadataAfterANewKey)
{
  TestBingSource source;
  source.HandleMetadata(QByteArray::fromStdString(BingMetadata("")));
  ASSERT_TRUE(source.IsReady());

  // The tile URL comes from the metadata for the new key, so until it
  // arrives no tiles can be made.
  uint64_t revision = source.TileRevision();
  source.SetApiKey("new-key");
  EXPECT_FALSE(source.IsReady());
  EXPECT_NE(revision, source.TileRevision());

  revision = source.TileRevision();
  source.HandleMetadata(QByteArray::fromStdString(BingMetadata("")));
  EXPECT_TRUE(source.IsReady());
  EXPECT_NE(revision, source.TileRevision());
}

/// Files that stand in for Bing's replies, one for each API key.
class BingReplies
{
public:
  /// What to pass to SetMetadataUrl().
  QString Url() const {return "file://" + dir_.path() + "/{api_key}.json";}

  void Write(const QString & api_key, const std::string & metadata) const
  {
    QFile file(dir_.filePath(api_key + ".json"));
    ASSERT_TRUE(file.open(QIODevice::WriteOnly));
    file.write(QByteArray::fromStdString(metadata));
  }

  /// Writes metadata for the key, with a logo.
  void WriteWithLogo(const QString & api_key) const
  {
    const QString logo_path = dir_.filePath("logo.png");
    QImage logo(40, 10, QImage::Format_ARGB32);
    logo.fill(Qt::blue);
    ASSERT_TRUE(logo.save(logo_path));
    Write(api_key, BingMetadata(QUrl::fromLocalFile(logo_path).toString().toStdString()));
  }

private:
  QTemporaryDir dir_;
};

TEST(BingSource, ClearingTheKeyDropsItsData)
{
  // The map kept requesting tiles with the URL it got for the old key (#1247).
  BingReplies replies;
  replies.WriteWithLogo("old");
  TestBingSource source;
  source.SetMetadataUrl(replies.Url());
  source.SetApiKey("old");
  ASSERT_TRUE(source.WaitForReplies(2));
  ASSERT_TRUE(source.IsReady());
  const auto view = View(15, 29.4, -98.6, 29.5, -98.5);
  ASSERT_NE("", source.GetAttribution(view));
  ASSERT_FALSE(source.GetAttributionLogo().isNull());
  ASSERT_NE("", source.GenerateTileUrl(3, 1, 2));

  source.SetApiKey("");
  EXPECT_FALSE(source.IsReady());
  EXPECT_EQ("", source.GetAttribution(view));
  EXPECT_TRUE(source.GetAttributionLogo().isNull());
  EXPECT_EQ("", source.GenerateTileUrl(3, 1, 2));
}

TEST(BingSource, IgnoresRepliesForAnEarlierKey)
{
  // They were used as if they were for the new key (#1247).
  BingReplies replies;
  replies.WriteWithLogo("old");
  replies.Write("rejected", R"({"statusCode": 401})");
  TestBingSource source;
  source.SetMetadataUrl(replies.Url());
  source.SetApiKey("old");
  source.SetApiKey("rejected");
  ASSERT_TRUE(source.WaitForReplies(2));
  EXPECT_FALSE(source.IsReady());
  EXPECT_EQ((std::vector<std::string>{"Bing authorization error: 401"}), source.Errors());

  source.SetApiKey("old");
  source.SetApiKey("");
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_FALSE(source.IsReady());

  // The logo is downloaded after the rest.
  source.ClearKeyWhenReady();
  source.SetApiKey("old");
  ASSERT_TRUE(source.WaitForReplies(2));
  EXPECT_EQ("", source.GetApiKey());
  EXPECT_TRUE(source.GetAttributionLogo().isNull());
}

TEST(BingSource, KeepsItsErrorUntilTheKeyIsSetAgain)
{
  // The display shows it for as long as there are no tiles (#1303).
  BingReplies replies;
  replies.Write("rejected", R"({"statusCode": 401})");
  replies.Write("good", BingMetadata(""));
  TestBingSource source;
  source.SetMetadataUrl(replies.Url());
  EXPECT_EQ("", source.Error());

  source.SetApiKey("rejected");
  EXPECT_EQ("", source.Error());
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_EQ("Bing authorization error: 401", source.Error());

  source.SetApiKey("missing");
  EXPECT_EQ("", source.Error());
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_EQ(0u, source.Error().find("Unable to reach Bing")) << source.Error();

  source.SetApiKey("good");
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_EQ("", source.Error());
}

TEST(BingSource, AsksAgainForTheSameKey)
{
  // This is how to try again after Bing couldn't be reached.
  BingReplies replies;
  TestBingSource source;
  source.SetMetadataUrl(replies.Url());
  source.SetApiKey("key");
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_FALSE(source.IsReady());

  replies.Write("key", BingMetadata(""));
  source.SetApiKey("key");
  ASSERT_TRUE(source.WaitForReplies(1));
  EXPECT_TRUE(source.IsReady());
}

TEST(BingSource, HasNoAttributionBeforeMetadata)
{
  TestBingSource source;
  EXPECT_EQ("", source.GetAttribution(View(15, 29.4, -98.6, 29.5, -98.5)));
  EXPECT_TRUE(source.GetAttributionLogo().isNull());
}

TEST(BingSource, CreditsProvidersCoveringTheView)
{
  TestBingSource source;
  source.HandleMetadata(QByteArray::fromStdString(BingMetadata("")));

  // Zoomed out over Europe, only the worldwide provider covers the view.
  EXPECT_EQ(
    "© 2026 Microsoft Corporation",
    source.GetAttribution(View(8, 48.0, 2.0, 49.0, 3.0)));

  // Zoomed in over San Antonio, both do.
  EXPECT_EQ(
    "© 2026 Microsoft Corporation, © 2026 Maxar",
    source.GetAttribution(View(15, 29.4, -98.6, 29.5, -98.5)));

  // Same place, but too far out for the first Maxar area, and the view
  // doesn't reach the second one.
  EXPECT_EQ(
    "© 2026 Microsoft Corporation",
    source.GetAttribution(View(12, 29.0, -98.9, 29.4, -98.7)));

  // A view that overlaps both Maxar areas still credits it once.
  EXPECT_EQ(
    "© 2026 Microsoft Corporation, © 2026 Maxar",
    source.GetAttribution(View(15, 29.0, -99.0, 30.0, -98.0)));

  // Across 180 degrees longitude, so its west edge is east of its east edge.
  EXPECT_EQ(
    "© 2026 Microsoft Corporation",
    source.GetAttribution(View(15, -20.0, 175.0, -15.0, -175.0)));

  // Level 0 is outside every provider's zoom range.
  EXPECT_EQ("", source.GetAttribution(View(0, -90.0, -180.0, 90.0, 180.0)));
}

TEST(BingSource, DownloadsTheBrandLogo)
{
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const QString logo_path = dir.filePath("logo.png");
  QImage logo(40, 10, QImage::Format_ARGB32);
  logo.fill(Qt::blue);
  ASSERT_TRUE(logo.save(logo_path));

  TestBingSource source;
  source.HandleMetadata(
    QByteArray::fromStdString(
      BingMetadata(QUrl::fromLocalFile(logo_path).toString().toStdString())));

  QDeadlineTimer deadline(5000);
  while (source.GetAttributionLogo().isNull() && !deadline.hasExpired()) {
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
  }
  ASSERT_FALSE(source.GetAttributionLogo().isNull());
  EXPECT_EQ(QSize(40, 10), source.GetAttributionLogo().size());
}

TEST(BingSource, ReportsWhenBingCantBeReached)
{
  // Offline, or when the name doesn't resolve, there's no reply to read a
  // status from; this used to be reported as "Bing authorization error: 0"
  // (#1023).
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  TestBingSource source;
  source.SetMetadataUrl(QUrl::fromLocalFile(dir.filePath("missing.json")).toString());
  source.SetApiKey("key");

  QDeadlineTimer deadline(5000);
  while (source.Errors().empty() && !deadline.hasExpired()) {
    QCoreApplication::processEvents(QEventLoop::AllEvents, 10);
  }
  ASSERT_EQ(1u, source.Errors().size());
  EXPECT_EQ(0u, source.Errors()[0].find("Unable to reach Bing")) << source.Errors()[0];
  EXPECT_FALSE(source.IsReady());
}

TEST(BingSource, ReportsMetadataItCantRead)
{
  TestBingSource source;
  source.HandleMetadata("<html>Service unavailable</html>");
  source.HandleMetadata("{}");
  const std::string unreadable = "Bing's imagery metadata couldn't be read.";
  EXPECT_EQ((std::vector<std::string>{unreadable, unreadable}), source.Errors());
  EXPECT_FALSE(source.IsReady());
}

TEST(BingSource, ReportsARejectedKey)
{
  TestBingSource source;
  source.HandleMetadata(R"({"statusCode": 401, "statusDescription": "Unauthorized"})");
  EXPECT_EQ((std::vector<std::string>{"Bing authorization error: 401"}), source.Errors());
  EXPECT_FALSE(source.IsReady());
}

TEST(WmtsSource, FindsTheArcGisServiceDescription)
{
  const QString usgs = "https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/"
    "MapServer";
  EXPECT_EQ(
    usgs + "?f=json",
    WmtsSource::ArcGisServiceInfoUrl(
      usgs + "/WMTS/tile/1.0.0/USGSImageryOnly/default/default028mm/{level}/{y}/{x}.png"));
  EXPECT_EQ(
    usgs + "?f=json", WmtsSource::ArcGisServiceInfoUrl(usgs + "/tile/{level}/{y}/{x}"));
  // Services can sit in folders.
  EXPECT_EQ(
    "https://example.com/arcgis/rest/services/Folder/Name/MapServer?f=json",
    WmtsSource::ArcGisServiceInfoUrl(
      "https://example.com/arcgis/rest/services/Folder/Name/MapServer/tile/{z}/{y}/{x}"));

  // Not ArcGIS MapServer tile URLs.
  EXPECT_EQ("", WmtsSource::ArcGisServiceInfoUrl("https://tile.openstreetmap.org/{z}/{x}/{y}.png"));
  EXPECT_EQ(
    "", WmtsSource::ArcGisServiceInfoUrl(
      "https://example.com/arcgis/rest/services/X/ImageServer/tile/{z}/{y}/{x}"));
  EXPECT_EQ("", WmtsSource::ArcGisServiceInfoUrl("file:///arcgis/rest/services/X/MapServer/{z}"));
}

TEST(WmtsSource, ReadsTheDeepestCachedArcGisLevel)
{
  // USGSImageryOnly reports maxScale 9027.977411, the scale of level 16.
  EXPECT_EQ(
    16, WmtsSource::ParseArcGisMaxLevel(
      ArcGisServiceInfo("\"minScale\":295828763.795777,\"maxScale\":9027.977411,")));
  // A maxScale between two levels allows the coarser one only.
  EXPECT_EQ(15, WmtsSource::ParseArcGisMaxLevel(ArcGisServiceInfo("\"maxScale\":12000,")));
  // maxLOD, when set, wins.
  EXPECT_EQ(
    12, WmtsSource::ParseArcGisMaxLevel(ArcGisServiceInfo("\"maxLOD\":12,\"maxScale\":0,")));
}

TEST(WmtsSource, IgnoresUnusableArcGisDescriptions)
{
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel(""));
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel("<html>Service unavailable</html>"));
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel("{\"error\":{\"code\":400}}"));
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel("{\"tileInfo\":{\"lods\":[]}}"));
  // A maxLOD the service doesn't list.
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel(ArcGisServiceInfo("\"maxLOD\":40,")));
}

TEST(WmtsSource, NeedsAnExplicitArcGisLimit)
{
  // Without maxLOD or a maxScale, the lods only describe the tiling scheme;
  // reporting its deepest level (23) would ask for tiles that aren't cached.
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel(ArcGisServiceInfo("\"maxScale\":0,")));
  EXPECT_EQ(-1, WmtsSource::ParseArcGisMaxLevel(ArcGisServiceInfo("")));
}

TEST(WmtsSource, AppliesTheServiceMaxZoom)
{
  TestWmtsSource source(19);
  int changes = 0;
  QObject::connect(&source, &WmtsSource::MaxZoomChanged, [&changes]() {++changes;});

  source.HandleServiceInfo(ArcGisServiceInfo("\"maxScale\":9027.977411,"));
  EXPECT_EQ(16, source.GetMaxZoom());
  EXPECT_EQ(1, changes);

  // The same answer again is not a change.
  source.HandleServiceInfo(ArcGisServiceInfo("\"maxScale\":9027.977411,"));
  EXPECT_EQ(1, changes);

  // A deeper cache raises it.
  source.HandleServiceInfo(ArcGisServiceInfo("\"maxLOD\":18,"));
  EXPECT_EQ(18, source.GetMaxZoom());
  EXPECT_EQ(2, changes);

  // Replies that can't be read, or that set no limit, keep the current value.
  source.HandleServiceInfo("not json");
  source.HandleServiceInfo(ArcGisServiceInfo("\"maxScale\":0,"));
  EXPECT_EQ(18, source.GetMaxZoom());
  EXPECT_EQ(2, changes);
}

TEST(WmtsSource, IgnoresServiceMaxZoomOutOfRange)
{
  TestWmtsSource source(16);
  int changes = 0;
  QObject::connect(&source, &WmtsSource::MaxZoomChanged, [&changes]() {++changes;});

  // Past the deepest level tile_map can draw: ignored, not clamped.
  source.HandleServiceInfo(
    ArcGisServiceInfo(
      "\"maxLOD\":" + std::to_string(WmtsSource::MAX_SUPPORTED_ZOOM + 1) + ",", 40));
  EXPECT_EQ(16, source.GetMaxZoom());

  // Below the source's minimum zoom (1 for WMTS).
  source.HandleServiceInfo(ArcGisServiceInfo("\"maxLOD\":0,"));
  EXPECT_EQ(16, source.GetMaxZoom());
  EXPECT_EQ(0, changes);

  // The deepest supported level itself is accepted.
  source.HandleServiceInfo(
    ArcGisServiceInfo(
      "\"maxLOD\":" + std::to_string(WmtsSource::MAX_SUPPORTED_ZOOM) + ",", 40));
  EXPECT_EQ(WmtsSource::MAX_SUPPORTED_ZOOM, source.GetMaxZoom());
  EXPECT_EQ(1, changes);
}

int main(int argc, char ** argv)
{
  // BingSource owns a QNetworkAccessManager, which needs an application.
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
