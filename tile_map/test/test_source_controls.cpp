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
#include <QAbstractButton>
#include <QApplication>
#include <QByteArray>
#include <QComboBox>
#include <QDialog>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QNetworkProxy>
#include <QObject>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QString>
#include <QStringAlgorithms>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>
#include <QtGlobal>
#include <yaml-cpp/yaml.h>

#include <cstddef>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/mapviz_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <tile_map/tile_map_plugin.hpp>

#include "swri_transform_util/transform_manager.h"

#include "./test_server.hpp"

// Adding, changing and deleting the sources of a Tile Map display with the
// controls in its form, as a user does.

namespace
{
rclcpp::Node::SharedPtr g_node;

const char PLACEHOLDER[] = "Custom WMTS Source...";
const char FIRST_URL[] = "https://example.com/first/{level}/{x}/{y}.png";
const char SECOND_URL[] = "https://example.com/second/{level}/{x}/{y}.png";

class TestTileMapPlugin : public tile_map::TileMapPlugin
{
public:
  using tile_map::TileMapPlugin::UpdateView;
};

/// Answers the dialogs that are opened while it exists, in this order.  Those
/// that weren't expected are dismissed, and fail the test.
class Answers
{
public:
  explicit Answers(std::vector<std::function<void(QDialog &)>> answers)
  : answers_(std::move(answers))
  {
    timer_.setInterval(5);
    QObject::connect(
      &timer_, &QTimer::timeout, [this]() {
        auto * dialog = qobject_cast<QDialog *>(QApplication::activeModalWidget());
        if (!dialog) {
          return;
        }
        if (next_ < answers_.size()) {
          answers_[next_](*dialog);
        } else {
          dialog->reject();
        }
        next_++;
      });
    timer_.start();
  }

  ~Answers() {EXPECT_EQ(answers_.size(), next_) << "dialogs were opened";}

private:
  std::vector<std::function<void(QDialog &)>> answers_;
  size_t next_ = 0;
  QTimer timer_;
};

/// Enters a name for the source.
auto Name(const QString & name)
{
  return [name](QDialog & dialog) {
           auto * input = qobject_cast<QInputDialog *>(&dialog);
           ASSERT_NE(nullptr, input);
           input->setTextValue(name);
           input->accept();
         };
}

/// Checks that the name that is suggested is @p name, and takes it.
auto SuggestedName(const QString & name)
{
  return [name](QDialog & dialog) {
           auto * input = qobject_cast<QInputDialog *>(&dialog);
           ASSERT_NE(nullptr, input);
           EXPECT_EQ(name, input->textValue());
           input->accept();
         };
}

/// Presses a button of a message that has @p text in it.
auto Press(QMessageBox::StandardButton button, const QString & text)
{
  return [button, text](QDialog & dialog) {
           auto * box = qobject_cast<QMessageBox *>(&dialog);
           if (!box || !box->button(button)) {
             ADD_FAILURE() << "This isn't the message about: " << text.toStdString();
             dialog.reject();
             return;
           }
           EXPECT_TRUE(box->text().contains(text)) << box->text().toStdString();
           if (box->button(QMessageBox::Cancel)) {
             // So that pressing Enter by accident is harmless.
             EXPECT_EQ(box->button(QMessageBox::Cancel), box->defaultButton());
           }
           box->button(button)->click();
         };
}

void Cancel(QDialog & dialog) {dialog.reject();}

class SourceControlsTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    QWidget * form = plugin_.GetConfigWidget(nullptr);
    sources_ = form->findChild<QComboBox *>("source_combo");
    url_ = form->findChild<QLineEdit *>("base_url_text");
    max_zoom_ = form->findChild<QSpinBox *>("max_zoom_spin_box");
    save_ = form->findChild<QPushButton *>("save_button");
    delete_ = form->findChild<QPushButton *>("delete_button");
    test_ = form->findChild<QPushButton *>("test_button");
    reset_cache_ = form->findChild<QPushButton *>("reset_cache_button");
    status_ = form->findChild<QLabel *>("status");
    for (const QWidget * widget : std::vector<QWidget *>{
        sources_, url_, max_zoom_, save_, delete_, test_, reset_cache_, status_})
    {
      ASSERT_NE(nullptr, widget);
    }
  }

  /// Loads two custom sources, and selects the first.
  void LoadTwoSources()
  {
    plugin_.LoadConfigPlugin(
      YAML::Load(
        std::string("custom_sources:\n") +
        "  - {name: First, type: wmts, max_zoom: 11, base_url: '" + FIRST_URL + "'}\n"
        "  - {name: Second, type: wmts, max_zoom: 12, base_url: '" + SECOND_URL + "'}\n"
        "source: First\n"), "");
  }

  void Select(const QString & name)
  {
    ASSERT_NE(-1, sources_->findText(name)) << name.toStdString();
    sources_->setCurrentText(name);
    Q_EMIT sources_->textActivated(name);
  }

  void TypeUrl(const QString & url)
  {
    url_->setText(url);
    Q_EMIT url_->textEdited(url);
  }

  YAML::Node Config()
  {
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin_.SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return YAML::Load(emitter.c_str());
  }

  /// The custom sources that a config gets, and their URLs.
  std::map<std::string, std::string> Saved()
  {
    std::map<std::string, std::string> urls;
    for (const YAML::Node & source : Config()["custom_sources"]) {
      urls[source["name"].as<std::string>()] = source["base_url"].as<std::string>();
    }
    return urls;
  }

  std::string Setting(const std::string & name) {return Config()[name].as<std::string>("");}

  std::string Status() const {return status_->text().toStdString();}

  TestTileMapPlugin plugin_;
  QComboBox * sources_ = nullptr;
  QLineEdit * url_ = nullptr;
  QSpinBox * max_zoom_ = nullptr;
  QPushButton * save_ = nullptr;
  QPushButton * delete_ = nullptr;
  QPushButton * test_ = nullptr;
  QPushButton * reset_cache_ = nullptr;
  QLabel * status_ = nullptr;
};

using Sources = std::map<std::string, std::string>;
}  // namespace

TEST_F(SourceControlsTest, AddsASource)
{
  Select(PLACEHOLDER);
  EXPECT_TRUE(save_->isEnabled());
  EXPECT_FALSE(delete_->isEnabled());
  EXPECT_FALSE(test_->isEnabled());
  TypeUrl(FIRST_URL);
  max_zoom_->setValue(14);
  EXPECT_EQ("Unsaved changes: click Save to apply them", Status());
  {
    Answers answers({Name("  First ")});
    save_->click();
  }
  EXPECT_EQ((Sources{{"First", FIRST_URL}}), Saved());
  EXPECT_EQ(14, Config()["custom_sources"][0]["max_zoom"].as<int>());
  EXPECT_EQ("First", sources_->currentText());
  EXPECT_EQ("OK", Status());
  // There is nothing left to save.
  EXPECT_FALSE(save_->isEnabled());
  EXPECT_TRUE(delete_->isEnabled());
  EXPECT_TRUE(test_->isEnabled());
}

TEST_F(SourceControlsTest, ChangesASource)
{
  LoadTwoSources();
  TypeUrl("https://example.com/new/{z}/{x}/{y}.png");
  max_zoom_->setValue(17);
  const int count = sources_->count();
  {
    Answers answers({SuggestedName("First")});
    save_->click();
  }
  EXPECT_EQ(
    (Sources{{"First", "https://example.com/new/{z}/{x}/{y}.png"}, {"Second", SECOND_URL}}),
    Saved());
  EXPECT_EQ(count, sources_->count());
  EXPECT_EQ("First", Setting("source"));
  EXPECT_EQ(17, max_zoom_->value());
}

TEST_F(SourceControlsTest, SavesACopyUnderAnotherName)
{
  LoadTwoSources();
  TypeUrl("https://example.com/new/{z}/{x}/{y}.png");
  {
    Answers answers({Name("Third")});
    save_->click();
  }
  Sources expected{{"First", FIRST_URL}, {"Second", SECOND_URL}};
  expected["Third"] = "https://example.com/new/{z}/{x}/{y}.png";
  EXPECT_EQ(expected, Saved());
  EXPECT_EQ("Third", Setting("source"));
}

TEST_F(SourceControlsTest, AsksBeforeReplacingAnotherSource)
{
  // It was replaced without a word, and its URL was lost.
  LoadTwoSources();
  Select(PLACEHOLDER);
  TypeUrl("https://example.com/new/{z}/{x}/{y}.png");
  {
    Answers answers({Name("Second"), Press(QMessageBox::Cancel, "Second"), Cancel});
    save_->click();
  }
  EXPECT_EQ((Sources{{"First", FIRST_URL}, {"Second", SECOND_URL}}), Saved());
  // What was typed can still be saved.
  EXPECT_EQ("https://example.com/new/{z}/{x}/{y}.png", url_->text());
  EXPECT_TRUE(save_->isEnabled());

  const int count = sources_->count();
  {
    Answers answers({Name("Second"), Press(QMessageBox::Yes, "Second")});
    save_->click();
  }
  EXPECT_EQ(
    (Sources{{"First", FIRST_URL}, {"Second", "https://example.com/new/{z}/{x}/{y}.png"}}),
    Saved());
  EXPECT_EQ(count, sources_->count());
}

TEST_F(SourceControlsTest, KeepsTheEntryForNewSources)
{
  // A source with its name took its place, and then there was no way to add
  // another source.
  Select(PLACEHOLDER);
  TypeUrl(FIRST_URL);
  {
    Answers answers({Name(PLACEHOLDER), Press(QMessageBox::Ok, PLACEHOLDER), Name("First")});
    save_->click();
  }
  EXPECT_EQ((Sources{{"First", FIRST_URL}}), Saved());
  EXPECT_NE(-1, sources_->findText(PLACEHOLDER));
}

TEST_F(SourceControlsTest, IgnoresSpacesAroundTheUrl)
{
  // Copying a URL often takes some along, and the server was asked for them.
  Select(PLACEHOLDER);
  TypeUrl(QString("  ") + FIRST_URL + " ");
  {
    Answers answers({Name("First")});
    save_->click();
  }
  EXPECT_EQ((Sources{{"First", FIRST_URL}}), Saved());
}

TEST_F(SourceControlsTest, WarnsAboutAUrlThatCannotWork)
{
  LoadTwoSources();
  const Sources before = Saved();
  TypeUrl("https://example.com/map.png");
  {
    Answers answers({Press(QMessageBox::Cancel, "missing {level}, {x}, {y}")});
    save_->click();
  }
  EXPECT_EQ(before, Saved());

  // It can be saved anyway.
  {
    Answers answers({Press(QMessageBox::Save, "missing"), SuggestedName("First")});
    save_->click();
  }
  EXPECT_EQ("https://example.com/map.png", Saved()["First"]);
}

TEST_F(SourceControlsTest, SavesNothingWithoutAName)
{
  LoadTwoSources();
  const Sources before = Saved();
  TypeUrl("https://example.com/new/{z}/{x}/{y}.png");
  const std::vector<std::function<void(QDialog &)>> without_a_name{Cancel, Name("  ")};
  for (const auto & answer : without_a_name) {
    Answers answers({answer});
    save_->click();
  }
  EXPECT_EQ(before, Saved());
  EXPECT_EQ("Unsaved changes: click Save to apply them", Status());
}

TEST_F(SourceControlsTest, DeletesASource)
{
  LoadTwoSources();
  {
    Answers answers({Press(QMessageBox::Cancel, "First")});
    delete_->click();
  }
  EXPECT_EQ((Sources{{"First", FIRST_URL}, {"Second", SECOND_URL}}), Saved());
  EXPECT_EQ("First", Setting("source"));
  {
    Answers answers({Press(QMessageBox::Ok, "First")});
    delete_->click();
  }
  EXPECT_EQ((Sources{{"Second", SECOND_URL}}), Saved());
  EXPECT_EQ(-1, sources_->findText("First"));
  // One that can't be deleted is shown instead.
  EXPECT_EQ("Carto", Setting("source"));
  EXPECT_FALSE(delete_->isEnabled());
}

TEST_F(SourceControlsTest, SelectingASourceDropsUnsavedChanges)
{
  LoadTwoSources();
  TypeUrl("https://example.com/new/{z}/{x}/{y}.png");
  Select("Second");
  EXPECT_EQ(SECOND_URL, url_->text());
  EXPECT_EQ(12, max_zoom_->value());
  EXPECT_FALSE(save_->isEnabled());
  Select("First");
  EXPECT_EQ(FIRST_URL, url_->text());
  EXPECT_EQ(11, max_zoom_->value());
}

TEST_F(SourceControlsTest, BuiltInSourcesAreReadOnly)
{
  for (const char * name : {"OpenStreetMap", "Stamen (toner)", "Carto"}) {
    SCOPED_TRACE(name);
    Select(name);
    EXPECT_FALSE(max_zoom_->isEnabled());
    EXPECT_FALSE(delete_->isEnabled());
    EXPECT_FALSE(save_->isEnabled());
  }
  Select("OpenStreetMap");
  EXPECT_FALSE(url_->isEnabled());
}

TEST_F(SourceControlsTest, SavesTheCartoKey)
{
  Select("Carto");
  TypeUrl(" carto_secret ");
  EXPECT_TRUE(save_->isEnabled());
  save_->click();
  EXPECT_EQ("carto_secret", Setting("carto_api_key"));
  EXPECT_EQ("", Setting("stadia_api_key"));
  EXPECT_EQ("", Setting("bing_api_key"));
  EXPECT_FALSE(save_->isEnabled());
  EXPECT_EQ("OK", Status());
  // It isn't a source of its own.
  EXPECT_EQ(Sources(), Saved());
}

TEST_F(SourceControlsTest, SavesTheStadiaKeyForEveryStamenSource)
{
  Select("Stamen (watercolor)");
  TypeUrl("stadia_secret");
  save_->click();
  EXPECT_EQ("stadia_secret", Setting("stadia_api_key"));
  EXPECT_EQ("", Setting("carto_api_key"));
  EXPECT_FALSE(save_->isEnabled());
  for (const char * name : {"Stamen (terrain)", "Stamen (toner)", "Stamen (watercolor)"}) {
    Select(name);
    EXPECT_EQ("stadia_secret", url_->text());
  }
}

TEST_F(SourceControlsTest, SavesTheBingKey)
{
  // Nothing listens at this proxy, so Bing doesn't get the key.
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::HttpProxy, "127.0.0.1", 9));
  Select("Bing Maps (terrain)");
  TypeUrl("bing_secret");
  save_->click();
  EXPECT_EQ("bing_secret", Setting("bing_api_key"));
  EXPECT_EQ("Waiting for Bing", Status());
  EXPECT_FALSE(save_->isEnabled());
  EXPECT_TRUE(WaitFor([this]() {return Status() != "Waiting for Bing";}));
  QNetworkProxy::setApplicationProxy(QNetworkProxy(QNetworkProxy::DefaultProxy));
}

TEST_F(SourceControlsTest, AKeyIsNotTheUrlOfANewSource)
{
  // The key stayed in the field, which then says that it has a URL.
  Select("Carto");
  TypeUrl("carto_secret");
  save_->click();
  Select(PLACEHOLDER);
  EXPECT_EQ("", url_->text());

  // The URL of another source is a useful start, though.
  Select("OpenStreetMap");
  Select(PLACEHOLDER);
  EXPECT_EQ("https://tile.openstreetmap.org/{level}/{x}/{y}.png", url_->text());
}

TEST_F(SourceControlsTest, TestsASource)
{
  TestServer server;
  plugin_.LoadConfigPlugin(
    YAML::Load(
      "custom_sources:\n"
      "  - {name: Local, type: wmts, max_zoom: 5, base_url: '" +
      server.Url("/{level}/{x}/{y}").toStdString() + "'}\n"
      "source: Local\n"), "");
  const auto is_done = [this]() {return Status().rfind("Testing", 0) != 0;};

  test_->click();
  EXPECT_FALSE(test_->isEnabled());
  EXPECT_TRUE(WaitFor(is_done));
  EXPECT_EQ(0u, Status().rfind("Test failed: HTTP 404", 0)) << Status();
  EXPECT_TRUE(test_->isEnabled());

  server.Serve("/1/0/0", "tile");
  test_->click();
  EXPECT_TRUE(WaitFor(is_done));
  EXPECT_EQ(
    "Test succeeded: HTTP 200, 4 bytes from " + server.Url("/1/0/0").toStdString(), Status());
  EXPECT_TRUE(test_->isEnabled());
}

TEST_F(SourceControlsTest, CannotTestUnsavedChanges)
{
  // The result turned the button back on, though it tests what was saved.
  TestServer server;
  plugin_.LoadConfigPlugin(
    YAML::Load(
      "custom_sources:\n"
      "  - {name: Local, type: wmts, max_zoom: 5, base_url: '" +
      server.Url("/{level}/{x}/{y}").toStdString() + "'}\n"
      "source: Local\n"), "");
  test_->click();
  TypeUrl(FIRST_URL);
  EXPECT_FALSE(test_->isEnabled());
  EXPECT_TRUE(WaitFor([this]() {return Status().rfind("Test failed", 0) == 0;})) << Status();
  EXPECT_FALSE(test_->isEnabled());
}

TEST_F(SourceControlsTest, ResettingTheCacheAsksForTheTilesAgain)
{
  TestServer server;
  QOpenGLWidget canvas;
  canvas.resize(200, 200);
  auto buffer = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
  mapviz::MapvizPlugin & base = plugin_;
  ASSERT_TRUE(
    base.Initialize(
      buffer, nullptr,
      std::make_shared<swri_transform_util::TransformManager>(g_node, buffer), &canvas));
  plugin_.LoadConfigPlugin(
    YAML::Load(
      "custom_sources:\n"
      "  - {name: Local, type: wmts, max_zoom: 5, base_url: '" +
      server.Url("/{level}/{x}/{y}").toStdString() + "'}\n"
      "source: Local\n"), "");
  plugin_.SetTargetFrame("wgs84");

  // The server has none of the tiles, so only a reset asks for them again.
  ASSERT_TRUE(plugin_.UpdateView(0.0, 0.0, 0.1));
  ASSERT_TRUE(WaitFor([&]() {return Status().rfind("Tile request failed", 0) == 0;}));
  const auto pause = []() {
      QTimer timer;
      timer.setSingleShot(true);
      timer.start(200);
      WaitFor([&timer]() {return !timer.isActive();});
    };
  int requests = 0;
  while (requests != server.Requests()) {
    requests = server.Requests();
    pause();
  }
  plugin_.UpdateView(0.0, 0.0, 0.1);
  pause();
  EXPECT_EQ(requests, server.Requests());

  reset_cache_->click();
  plugin_.UpdateView(0.0, 0.0, 0.1);
  EXPECT_TRUE(WaitFor([&]() {return server.Requests() > requests;}));
  plugin_.Shutdown();
}

int main(int argc, char ** argv)
{
  // Resetting the cache mustn't delete the user's tiles.
  QTemporaryDir scratch;
  qputenv("XDG_CACHE_HOME", scratch.path().toLocal8Bit());
  // The test runs headless; see the ENV set on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_source_controls");

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
