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
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QImage>
#include <QInputDialog>
#include <QLabel>
#include <QList>
#include <QMessageBox>
#include <QNetworkProxy>
#include <QObject>
#include <QOpenGLWidget>
#include <QPainter>
#include <QRect>
#include <QRgb>
#include <QString>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>
#include <Qt>
#include <QtGlobal>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/read_setting.hpp>
#include <mapviz/settings_check.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tile_map/terrain.hpp>
#include <tile_map/tile_map_plugin.hpp>

#include "swri_transform_util/transform_manager.h"

namespace
{
rclcpp::Node::SharedPtr g_node;

/// These are protected.
class TestTileMapPlugin : public tile_map::TileMapPlugin
{
public:
  using tile_map::TileMapPlugin::CurrentAttribution;
  using tile_map::TileMapPlugin::CurrentMaxZoom;
  using tile_map::TileMapPlugin::HandleTileFailure;
  using tile_map::TileMapPlugin::Paint;
  using tile_map::TileMapPlugin::SaveCustomSource;
  using tile_map::TileMapPlugin::SelectSource;
  using tile_map::TileMapPlugin::TestTileSource;
  using tile_map::TileMapPlugin::UpdateView;
};

/// Paints the plugin onto a transparent canvas of the given size.
QImage PaintCanvas(TestTileMapPlugin & plugin, int width, int height)
{
  QImage canvas(width, height, QImage::Format_ARGB32);
  canvas.fill(Qt::transparent);
  QPainter painter(&canvas);
  plugin.Paint(&painter, 0.0, 0.0, 1.0);
  painter.end();
  return canvas;
}

/// True if any pixel in the rectangle has been painted.
bool IsPainted(const QImage & canvas, const QRect & area)
{
  for (int y = area.top(); y <= area.bottom(); ++y) {
    for (int x = area.left(); x <= area.right(); ++x) {
      if (qAlpha(canvas.pixel(x, y)) != 0) {
        return true;
      }
    }
  }
  return false;
}

YAML::Node Save(tile_map::TileMapPlugin & plugin)
{
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;

  return YAML::Load(emitter.c_str());
}

YAML::Node SaveAfterLoading(tile_map::TileMapPlugin & plugin, const std::string & yaml)
{
  plugin.LoadConfigPlugin(YAML::Load(yaml), "");
  return Save(plugin);
}

const char kCustomSource[] =
  "custom_sources:\n"
  "  - base_url: https://tile.openstreetmap.org/{level}/{x}/{y}.png\n"
  "    max_zoom: 15\n"
  "    name: OSM Basemap\n"
  "    type: wmts\n"
  "source: OSM Basemap\n";

/// The names of the custom sources in a saved config.
std::vector<std::string> CustomSourceNames(const YAML::Node & saved)
{
  std::vector<std::string> names;
  for (const YAML::Node & source : saved["custom_sources"]) {
    names.push_back(source["name"].as<std::string>());
  }
  return names;
}

/// Qt only warns when a connection made by name fails, so collect those
/// warnings.
std::vector<std::string> g_connect_warnings;

void CollectConnectWarnings(
  QtMsgType type, const QMessageLogContext & context, const QString & message)
{
  (void)context;
  if (type == QtWarningMsg && message.startsWith("QObject::connect")) {
    g_connect_warnings.push_back(message.toStdString());
  }
}
}  // namespace

TEST(TileMapSignals, ConnectsEverySignal)
{
  // A signal that doesn't exist, such as QComboBox::activated(QString), which
  // Qt 6 removed, leaves its control doing nothing when it is used.
  g_connect_warnings.clear();
  QtMessageHandler previous_handler = qInstallMessageHandler(CollectConnectWarnings);
  {
    tile_map::TileMapPlugin plugin;
    plugin.SetNode(*g_node);
  }
  qInstallMessageHandler(previous_handler);

  for (const std::string & warning : g_connect_warnings) {
    ADD_FAILURE() << warning;
  }
}

TEST(TileMapShutdown, IsSafeWithoutAnOpenGLContext)
{
  // It frees the display's textures, which needs the canvas's context.  A
  // canvas that was never shown doesn't have one.
  QOpenGLWidget canvas;
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.Shutdown();
  EXPECT_TRUE(plugin.Initialize(&canvas));
  plugin.Shutdown();
}

TEST(TileMapConfig, KeepsEveryControl)
{
  // #1379.  These two describe a source, and the tests below save those.
  const mapviz::SettingsCheck check = mapviz::CheckSettings(
    [] {
      auto plugin = std::make_shared<tile_map::TileMapPlugin>();
      plugin->SetNode(*g_node);
      return plugin;
    }, {"base_url_text", "max_zoom_spin_box"});
  for (const std::string & problem : check.problems) {
    ADD_FAILURE() << problem;
  }
  EXPECT_GT(check.settings, 0);
}

TEST(TileMapConfig, SelectsCustomSourceWithSpaceInName)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);

  // A custom source whose name contained a space used to be replaced by the
  // default source on reload (#858).
  YAML::Node saved = SaveAfterLoading(plugin, kCustomSource);

  EXPECT_EQ("OSM Basemap", saved["source"].as<std::string>());
}

TEST(TileMapConfig, RoundTripsCustomSource)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(plugin, kCustomSource);

  ASSERT_EQ(1u, saved["custom_sources"].size());
  const YAML::Node source = saved["custom_sources"][0];
  EXPECT_EQ("OSM Basemap", source["name"].as<std::string>());
  EXPECT_EQ(
    "https://tile.openstreetmap.org/{level}/{x}/{y}.png",
    source["base_url"].as<std::string>());
  EXPECT_EQ(15, source["max_zoom"].as<int>());
  EXPECT_EQ("wmts", source["type"].as<std::string>());
}

TEST(TileMapConfig, SurvivesASecondReload)
{
  tile_map::TileMapPlugin first;
  first.SetNode(*g_node);
  YAML::Node saved = SaveAfterLoading(first, kCustomSource);

  // What was saved has to load back to the same selection.
  YAML::Emitter emitter;
  emitter << saved;
  tile_map::TileMapPlugin second;
  second.SetNode(*g_node);
  YAML::Node saved_again = SaveAfterLoading(second, emitter.c_str());

  EXPECT_EQ("OSM Basemap", saved_again["source"].as<std::string>());
  EXPECT_EQ(1u, saved_again["custom_sources"].size());
}

TEST(TileMapConfig, SkipsCustomSourceOfUnknownType)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);

  // A type other than wmts or bing used to leave the source null, and loading
  // crashed on it.
  YAML::Node saved = SaveAfterLoading(
    plugin,
    "custom_sources:\n"
    "  - base_url: https://example.com/{level}/{x}/{y}.png\n"
    "    max_zoom: 15\n"
    "    name: Future Source\n"
    "    type: tms\n"
    "  - base_url: https://tile.openstreetmap.org/{level}/{x}/{y}.png\n"
    "    max_zoom: 15\n"
    "    name: OSM Basemap\n"
    "    type: wmts\n"
    "source: OSM Basemap\n");

  EXPECT_EQ(std::vector<std::string>{"OSM Basemap"}, CustomSourceNames(saved));
  EXPECT_EQ("OSM Basemap", saved["source"].as<std::string>());
}

TEST(TileMapConfig, KeepsTheNameOfAMissingSource)
{
  // Carto was shown without a word, and replaced the name when the config was
  // saved (#1248).
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  QWidget * widget = plugin.GetConfigWidget(nullptr);
  auto * status = widget->findChild<QLabel *>(QString("status"));
  auto * combo = widget->findChild<QComboBox *>(QString("source_combo"));
  ASSERT_NE(nullptr, status);
  ASSERT_NE(nullptr, combo);
  const std::string shown = combo->currentText().toStdString();
  const auto warning = [&shown](const std::string & name) {
      return "There is no tile source named \"" + name + "\"; showing " + shown + " instead";
    };

  YAML::Node saved = SaveAfterLoading(plugin, "source: Not Here");
  EXPECT_EQ(warning("Not Here"), status->text().toStdString());
  EXPECT_EQ(shown, combo->currentText().toStdString());
  EXPECT_EQ("Not Here", saved["source"].as<std::string>());

  // One that is skipped is missing too.
  saved = SaveAfterLoading(
    plugin,
    "custom_sources:\n"
    "  - {name: Future Source, type: tms}\n"
    "source: Future Source\n");
  EXPECT_EQ(warning("Future Source"), status->text().toStdString());
  EXPECT_EQ("Future Source", saved["source"].as<std::string>());

  // Until a source is selected, even the one already shown.
  plugin.SelectSource(combo->currentText());
  EXPECT_EQ("OK", status->text().toStdString());
  EXPECT_EQ(shown, Save(plugin)["source"].as<std::string>());

  saved = SaveAfterLoading(plugin, "source: Not Here");
  EXPECT_EQ("Not Here", saved["source"].as<std::string>());
  saved = SaveAfterLoading(plugin, kCustomSource);
  EXPECT_EQ("OK", status->text().toStdString());
  EXPECT_EQ("OSM Basemap", saved["source"].as<std::string>());
}

TEST(TileMapConfig, SkipsCustomSourceMissingFields)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);

  YAML::Node saved = SaveAfterLoading(
    plugin,
    "custom_sources:\n"
    "  - base_url: https://example.com/{level}/{x}/{y}.png\n"
    "    max_zoom: 15\n"
    "  - name: No URL\n"
    "    max_zoom: 15\n"
    "  - name: No Zoom\n"
    "    base_url: https://example.com/{level}/{x}/{y}.png\n");

  EXPECT_TRUE(CustomSourceNames(saved).empty());
}

/// Loads @p yaml, expecting it to be reported as having settings that can't be
/// read, and returns what is saved afterwards.  The report has to name @p unreadable.
YAML::Node SaveAfterLoadingBadConfig(
  const std::string & yaml, const std::vector<std::string> & unreadable)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);
  try {
    plugin.LoadConfigPlugin(YAML::Load(yaml), "");
    ADD_FAILURE() << "The unreadable settings weren't reported";
  } catch (const mapviz::UnreadableSettings & e) {
    const std::string message = std::string("; ") + e.what();
    for (const std::string & key : unreadable) {
      EXPECT_NE(std::string::npos, message.find("; " + key + " (")) << key << ": " << message;
    }
  }
  return Save(plugin);
}

TEST(TileMapConfig, LosesOnlyTheSettingsThatCannotBeRead)
{
  // A setting that can't be read used to keep all the ones after it from
  // loading (see #1182).
  const YAML::Node saved = SaveAfterLoadingBadConfig(
    "custom_sources:\n"
    "  - {name: Bad Zoom, base_url: 'https://example.com/{level}/{x}/{y}.png', max_zoom: far}\n"
    "  - not a source\n"
    "  - ~\n"
    "  - {name: Good, base_url: 'https://example.com/{level}/{x}/{y}.png', max_zoom: 15}\n"
    "carto_api_key: [1]\n"
    "stadia_api_key: stadia-key\n"
    "source: Good\n"
    "render_25d: {enabled: maybe, exaggeration: high, shading_strength: 0.3}\n"
    "topographic: {contour_interval: wide, contour_labels: false, enabled: true}\n",
    {"custom_sources[0].max_zoom", "custom_sources[1]", "custom_sources[2]", "carto_api_key",
      "render_25d.enabled", "render_25d.exaggeration", "topographic.contour_interval"});

  EXPECT_EQ(std::vector<std::string>{"Good"}, CustomSourceNames(saved));
  EXPECT_EQ("stadia-key", saved["stadia_api_key"].as<std::string>());
  EXPECT_EQ("Good", saved["source"].as<std::string>());
  EXPECT_FALSE(saved["render_25d"]["enabled"].as<bool>());
  EXPECT_DOUBLE_EQ(2.0, saved["render_25d"]["exaggeration"].as<double>());
  EXPECT_DOUBLE_EQ(0.3, saved["render_25d"]["shading_strength"].as<double>());
  EXPECT_FALSE(saved["topographic"]["contour_labels"].as<bool>());
  EXPECT_TRUE(saved["topographic"]["enabled"].as<bool>());
}

TEST(TileMapConfig, LoadsTheRestWhenAGroupOfSettingsCannotBeRead)
{
  for (const std::string group : {"custom_sources", "render_25d", "topographic"}) {
    SCOPED_TRACE(group);
    const YAML::Node saved = SaveAfterLoadingBadConfig(
      group + ": none\nstadia_api_key: stadia-key\nsource: Carto\n", {group});
    EXPECT_EQ("stadia-key", saved["stadia_api_key"].as<std::string>());
    EXPECT_EQ("Carto", saved["source"].as<std::string>());
  }
}

TEST(TileMapConfig, KeepsBuiltInSourcesNamedByCustomSources)
{
  // A custom source named after a built-in one used to replace it, and the
  // API keys, which are kept by the built-in sources, then crashed both
  // loading and saving.
  const std::vector<std::string> built_in_names = {
    "Bing Maps (terrain)", "Carto", "Stamen (terrain)", "Stamen (toner)",
    "Stamen (watercolor)", "OpenStreetMap", "USGS Satellite"};

  for (const std::string & name : built_in_names) {
    tile_map::TileMapPlugin plugin;
    plugin.SetNode(*g_node);

    YAML::Node saved = SaveAfterLoading(
      plugin,
      "custom_sources:\n"
      "  - base_url: https://example.com/{level}/{x}/{y}.png\n"
      "    max_zoom: 15\n"
      "    name: \"" + name + "\"\n"
      "    type: wmts\n"
      "bing_api_key: bing-key\n"
      "carto_api_key: carto-key\n"
      "stadia_api_key: stadia-key\n"
      "source: \"" + name + "\"\n");

    EXPECT_TRUE(CustomSourceNames(saved).empty()) << name;
    EXPECT_EQ("bing-key", saved["bing_api_key"].as<std::string>()) << name;
    EXPECT_EQ("carto-key", saved["carto_api_key"].as<std::string>()) << name;
    EXPECT_EQ("stadia-key", saved["stadia_api_key"].as<std::string>()) << name;
    EXPECT_EQ(name, saved["source"].as<std::string>());
  }
}

TEST(TileMapConfig, WontSaveCustomSourceUnderBuiltInName)
{
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load(kCustomSource), "");

  // Answers the dialogs that saving opens: the name prompt gets "Carto"
  // first, which should be refused with a warning, and then "My Carto".
  const std::vector<QString> answers = {"Carto", "My Carto"};
  size_t prompts = 0;
  int warnings = 0;
  QTimer answerer;
  answerer.setInterval(10);
  QObject::connect(
    &answerer, &QTimer::timeout, [&]() {
      QWidget * modal = QApplication::activeModalWidget();
      if (auto * input = qobject_cast<QInputDialog *>(modal)) {
        if (prompts < answers.size()) {
          input->setTextValue(answers[prompts]);
          input->accept();
        } else {
          input->reject();
        }
        ++prompts;
      } else if (auto * box = qobject_cast<QMessageBox *>(modal)) {
        ++warnings;
        box->accept();
      }
    });
  answerer.start();
  plugin.SaveCustomSource();
  answerer.stop();

  EXPECT_EQ(2u, prompts);
  EXPECT_EQ(1, warnings);

  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;
  YAML::Node saved = YAML::Load(emitter.c_str());

  EXPECT_EQ(
    (std::vector<std::string>{"My Carto", "OSM Basemap"}), CustomSourceNames(saved));
  EXPECT_EQ("My Carto", saved["source"].as<std::string>());
  EXPECT_TRUE(saved["carto_api_key"]);
}

TEST(TileMapAttribution, CreditsEachBuiltInSource)
{
  // The credit lines required by each provider's terms of use.
  const std::vector<std::pair<std::string, QString>> expected = {
    {"Carto", "© OpenStreetMap contributors, © CARTO"},
    {"OpenStreetMap", "© OpenStreetMap contributors"},
    {"Stamen (terrain)", "© Stadia Maps © Stamen Design © OpenMapTiles © OpenStreetMap"},
    {"Stamen (toner)", "© Stadia Maps © Stamen Design © OpenMapTiles © OpenStreetMap"},
    {"Stamen (watercolor)", "© Stadia Maps © Stamen Design © OpenStreetMap"},
    {"USGS Satellite", "USDA, USGS The National Map: Orthoimagery"},
    // Bing's credits come from its metadata, which needs an API key.
    {"Bing Maps (terrain)", ""},
  };

  for (const auto & source : expected) {
    TestTileMapPlugin plugin;
    plugin.SetNode(*g_node);
    plugin.LoadConfigPlugin(YAML::Load("source: " + source.first), "");
    EXPECT_EQ(source.second, plugin.CurrentAttribution()) << source.first;
  }
}

TEST(TileMapSources, UsgsStopsAtTheDeepestCachedLevel)
{
  // basemap.nationalmap.gov answers HTTP 400 for USGSImageryOnly tiles past
  // level 16, so asking for more leaves the map blank when zoomed in.
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load("source: USGS Satellite"), "");
  EXPECT_EQ(16, plugin.CurrentMaxZoom());
}

TEST(TileMapSources, CartoStopsAtTheDeepestServedLevel)
{
  // Carto answers HTTP 403 for tiles past level 18, which left the map blurry
  // and full of errors when zoomed in.
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load("source: Carto"), "");
  EXPECT_EQ(18, plugin.CurrentMaxZoom());
}

TEST(TileMapStatus, AsksForABingKey)
{
  // Without one the map is blank, which isn't "OK".
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  auto * status = plugin.GetConfigWidget(nullptr)->findChild<QLabel *>(QString("status"));
  ASSERT_NE(nullptr, status);
  plugin.LoadConfigPlugin(YAML::Load("source: Bing Maps (terrain)"), "");
  EXPECT_EQ("Enter a Bing API key and click Save", status->text().toStdString());
  plugin.LoadConfigPlugin(YAML::Load("source: Carto"), "");
  EXPECT_EQ("OK", status->text().toStdString());
}

TEST(TileMapStatus, KeepsShowingABingError)
{
  // The next frame replaced it with "OK", though the map was blank (#1303).
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  auto * status = plugin.GetConfigWidget(nullptr)->findChild<QLabel *>(QString("status"));
  ASSERT_NE(nullptr, status);
  const auto text = [status]() {return status->text().toStdString();};

  // Nothing listens at this proxy, so Bing can't be reached.
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::HttpProxy, "127.0.0.1", 9));
  plugin.LoadConfigPlugin(
    YAML::Load("{source: Bing Maps (terrain), bing_api_key: secret}"), "");
  EXPECT_EQ("Waiting for Bing", text());
  for (int i = 0; i < 1000 && text() == "Waiting for Bing"; i++) {
    QApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const std::string error = text();
  EXPECT_EQ(0u, error.find("Unable to reach Bing")) << error;
  EXPECT_EQ(std::string::npos, error.find("secret")) << error;

  // Selecting the source again updates the status, as each frame does.
  plugin.LoadConfigPlugin(YAML::Load("source: Bing Maps (terrain)"), "");
  EXPECT_EQ(error, text());
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::DefaultProxy));
}

TEST(TileMapStatus, DoesNotShowApiKeys)
{
  // Status messages are logged too, and end up in screenshots and bug reports.
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  auto * status = plugin.GetConfigWidget(nullptr)->findChild<QLabel *>(QString("status"));
  ASSERT_NE(nullptr, status);
  const auto expect_hidden = [status](const std::string & expected) {
      const std::string text = status->text().toStdString();
      EXPECT_EQ(0u, text.rfind(expected, 0)) << text;
      EXPECT_EQ(std::string::npos, text.find("secret")) << text;
      EXPECT_EQ(std::string::npos, status->toolTip().toStdString().find("secret"));
    };

  plugin.HandleTileFailure(
    "https://example.com/3/4/5.png?key=secret",
    "Error transferring https://example.com/3/4/5.png?key=secret");
  expect_hidden("Tile request failed: Error transferring https://example.com/3/4/5.png?key=...");

  // Tiles on disk take the same path as ones from a server.
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const std::string root = "file://" + dir.path().toStdString();
  plugin.LoadConfigPlugin(
    YAML::Load(
      "custom_sources:\n"
      "  - name: Private\n"
      "    base_url: " + root + "/{level}/{x}/{y}.png?key=secret\n"
      "    max_zoom: 15\n"
      "source: Private\n"),
    "");
  const auto test_source = [&plugin, status]() {
      plugin.TestTileSource();
      for (int i = 0; i < 1000 && status->text().toStdString().rfind("Testing", 0) == 0; i++) {
        QApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    };

  test_source();
  expect_hidden("Test failed: ");

  ASSERT_TRUE(QDir(dir.path()).mkpath("1/0"));
  ASSERT_TRUE(QImage(4, 4, QImage::Format_RGB32).save(dir.path() + "/1/0/0.png"));
  test_source();
  expect_hidden("Test succeeded: ");
}

TEST(TileMapAttribution, PaintsInTheBottomRightCorner)
{
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load("source: Carto"), "");

  const QImage canvas = PaintCanvas(plugin, 400, 300);

  // Just inside the margin at the bottom right, and nowhere near the top or
  // the left edge.
  EXPECT_TRUE(IsPainted(canvas, QRect(380, 280, 10, 10)));
  EXPECT_FALSE(IsPainted(canvas, QRect(0, 0, 400, 200)));
  EXPECT_FALSE(IsPainted(canvas, QRect(0, 0, 50, 300)));
  // The margin itself stays clear.
  EXPECT_FALSE(IsPainted(canvas, QRect(396, 0, 4, 300)));
  EXPECT_FALSE(IsPainted(canvas, QRect(0, 296, 400, 4)));
}

TEST(TileMapAttribution, WrapsOnANarrowCanvas)
{
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load("source: Stamen (terrain)"), "");

  // Too narrow for the credit on one line; it has to wrap instead of
  // running off the left edge.
  const QImage canvas = PaintCanvas(plugin, 120, 300);

  EXPECT_TRUE(IsPainted(canvas, QRect(100, 280, 10, 10)));
  EXPECT_FALSE(IsPainted(canvas, QRect(0, 0, 4, 300)));
}

TEST(TileMap25d, IsOffByDefault)
{
  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);
  YAML::Node saved = SaveAfterLoading(plugin, "source: OpenStreetMap");

  ASSERT_TRUE(saved["render_25d"]);
  EXPECT_FALSE(saved["render_25d"]["enabled"].as<bool>());
  EXPECT_TRUE(saved["render_25d"]["terrain_shading"].as<bool>());
  EXPECT_DOUBLE_EQ(0.6, saved["render_25d"]["shading_strength"].as<double>());
  EXPECT_DOUBLE_EQ(2.0, saved["render_25d"]["exaggeration"].as<double>());
  EXPECT_TRUE(saved["render_25d"]["buildings"].as<bool>());
  EXPECT_EQ("overpass", saved["render_25d"]["building_source"].as<std::string>());
  // The lean is the canvas's now, saved with mapviz's own settings.
  EXPECT_FALSE(saved["render_25d"]["lean"]);
  EXPECT_TRUE(saved["render_25d"]["trees"].as<bool>());
  EXPECT_EQ("imagery", saved["render_25d"]["tree_source"].as<std::string>());
  EXPECT_TRUE(saved["render_25d"]["imagery_textures"].as<bool>());
  EXPECT_EQ(
    "https://overpass-api.de/api/interpreter",
    saved["render_25d"]["overpass_url"].as<std::string>());
}

TEST(TileMap25d, RoundTripsItsSettings)
{
  const char config[] =
    "source: OpenStreetMap\n"
    "render_25d:\n"
    "  enabled: true\n"
    "  terrain_shading: false\n"
    "  shading_strength: 0.3\n"
    "  exaggeration: 4.5\n"
    "  buildings: false\n"
    "  building_source: stadia\n"
    "  trees: false\n"
    "  tree_source: osm\n"
    "  imagery_textures: false\n"
    "  lean: 1.2\n"
    "  overpass_url: https://overpass.example.com/api/interpreter\n";

  tile_map::TileMapPlugin plugin;
  plugin.SetNode(*g_node);
  YAML::Node saved = SaveAfterLoading(plugin, config);

  ASSERT_TRUE(saved["render_25d"]);
  EXPECT_TRUE(saved["render_25d"]["enabled"].as<bool>());
  EXPECT_FALSE(saved["render_25d"]["terrain_shading"].as<bool>());
  EXPECT_DOUBLE_EQ(0.3, saved["render_25d"]["shading_strength"].as<double>());
  EXPECT_DOUBLE_EQ(4.5, saved["render_25d"]["exaggeration"].as<double>());
  EXPECT_FALSE(saved["render_25d"]["buildings"].as<bool>());
  EXPECT_EQ("stadia", saved["render_25d"]["building_source"].as<std::string>());
  EXPECT_FALSE(saved["render_25d"]["trees"].as<bool>());
  EXPECT_EQ("osm", saved["render_25d"]["tree_source"].as<std::string>());
  EXPECT_FALSE(saved["render_25d"]["imagery_textures"].as<bool>());
  // A lean from before it was shared is read by mapviz, not kept here.
  EXPECT_FALSE(saved["render_25d"]["lean"]);
  EXPECT_EQ(
    "https://overpass.example.com/api/interpreter",
    saved["render_25d"]["overpass_url"].as<std::string>());
}

TEST(TileMap25d, CreditsTheDataItDraws)
{
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);

  plugin.LoadConfigPlugin(YAML::Load("source: OpenStreetMap"), "");
  EXPECT_EQ("© OpenStreetMap contributors", plugin.CurrentAttribution());

  plugin.LoadConfigPlugin(
    YAML::Load("source: OpenStreetMap\nrender_25d: {enabled: true}"), "");
  EXPECT_EQ(
    "© OpenStreetMap contributors | " + tile_map::terrarium::Attribution({}) +
    " | Buildings: © OpenStreetMap contributors",
    plugin.CurrentAttribution());

  plugin.LoadConfigPlugin(
    YAML::Load(
      "source: OpenStreetMap\n"
      "render_25d: {enabled: true, terrain_shading: false, building_source: stadia}"), "");
  EXPECT_EQ(
    "© OpenStreetMap contributors | Buildings: © Stadia Maps © OpenMapTiles © OpenStreetMap",
    plugin.CurrentAttribution());

  // Mapped trees come from the same data as the buildings.
  plugin.LoadConfigPlugin(
    YAML::Load(
      "source: OpenStreetMap\n"
      "render_25d: {enabled: true, terrain_shading: false, building_source: overpass,\n"
      "  tree_source: osm}"), "");
  EXPECT_EQ(
    "© OpenStreetMap contributors | Buildings and trees: © OpenStreetMap contributors",
    plugin.CurrentAttribution());
  plugin.LoadConfigPlugin(
    YAML::Load(
      "source: OpenStreetMap\n"
      "render_25d: {enabled: true, terrain_shading: false, buildings: false}"), "");
  EXPECT_EQ(
    "© OpenStreetMap contributors | Trees: © OpenStreetMap contributors",
    plugin.CurrentAttribution());

  // Nothing extra drawn, nothing extra to credit.  (Trees found in the
  // imagery are credited with the imagery.)
  plugin.LoadConfigPlugin(
    YAML::Load(
      "source: OpenStreetMap\n"
      "render_25d: {enabled: true, terrain_shading: false, buildings: false,\n"
      "  tree_source: imagery}"), "");
  EXPECT_EQ("© OpenStreetMap contributors", plugin.CurrentAttribution());
}

TEST(TileMapView, CoversTheViewInAFrameInDegrees)
{
  // The scale is in degrees per pixel in wgs84, but was taken as meters, so
  // only a few tiny tiles in the middle were drawn (#1311).  The credits
  // follow the zoom level and the area that are drawn.
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::HttpProxy, "127.0.0.1", 9));
  {
    QOpenGLWidget canvas;
    canvas.resize(800, 600);
    TestTileMapPlugin plugin;
    plugin.SetNode(*g_node);
    auto buffer = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    mapviz::MapvizPlugin & base = plugin;
    ASSERT_TRUE(
      base.Initialize(
        buffer, nullptr,
        std::make_shared<swri_transform_util::TransformManager>(g_node, buffer), &canvas));
    plugin.LoadConfigPlugin(
      YAML::Load(
        "custom_sources:\n"
        "  - {name: None, type: wmts, max_zoom: 19, base_url: 'file:///none/{z}/{x}/{y}.png'}\n"
        "source: None\n"
        "render_25d: {enabled: true, buildings: false, trees: false}\n"), "");
    plugin.SetTargetFrame("wgs84");
    const auto credits = [&plugin](double x, double y, double scale, const char * area) {
        EXPECT_TRUE(plugin.UpdateView(x, y, scale));
        return plugin.CurrentAttribution().contains(area);
      };

    // Views 8 degrees wide, next to Australia's area and across 180 degrees
    // from New Zealand's, with the view on either side of the line.
    EXPECT_TRUE(credits(153.0, -25.0, 0.01, "Australia"));
    EXPECT_FALSE(credits(158.0, -25.0, 0.01, "Australia"));
    EXPECT_TRUE(credits(-179.5, -40.0, 0.01, "New Zealand"));
    EXPECT_TRUE(credits(180.5, -40.0, 0.01, "New Zealand"));
    // 10 degrees past the line, it is out of view.
    EXPECT_FALSE(credits(190.0, -40.0, 0.01, "New Zealand"));
    // Coarse levels, for views of the whole map, only use global data.
    EXPECT_FALSE(credits(135.0, -25.0, 0.3, "Australia"));

    plugin.SetTargetFrame("unconnected");
    EXPECT_FALSE(plugin.UpdateView(0.0, 0.0, 1.0));
    plugin.Shutdown();
  }
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::DefaultProxy));
}

TEST(TileMapAttribution, PaintsNothingWithoutAnAttribution)
{
  TestTileMapPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load(kCustomSource), "");

  const QImage canvas = PaintCanvas(plugin, 400, 300);

  EXPECT_FALSE(IsPainted(canvas, canvas.rect()));
}

int main(int argc, char ** argv)
{
  // The plugin builds a QWidget based config panel in its constructor, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_tile_map_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
