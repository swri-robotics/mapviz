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
#include <QCoreApplication>
#include <QDialogButtonBox>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QListWidgetItem>
#include <QOpenGLWidget>
#include <QPushButton>
#include <QRadioButton>
#include <QSpinBox>
#include <QString>
#include <QTest>
#include <QTimer>
#include <Qt>
#include <QWidget>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <class_loader/class_loader.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
rclcpp::Node::SharedPtr g_node;

/// Stands in for the map canvas, which some displays repaint when a setting
/// changes.  It is never shown, so no OpenGL context is needed.
std::unique_ptr<QOpenGLWidget> g_canvas;

/// A topic of each type that a display can show, and one that none can.
const std::vector<std::string> & PublishedTypes()
{
  static const std::vector<std::string> types = {
    "geometry_msgs/msg/Pose",
    "geometry_msgs/msg/PoseStamped",
    "gps_msgs/msg/GPSFix",
#ifdef MAPVIZ_PLUGINS_HAVE_GNSS_FIX
    "gps_msgs/msg/GNSSFix",
#endif
    "marti_common_msgs/msg/Float32Stamped",
    "marti_common_msgs/msg/Float64Stamped",
    "marti_common_msgs/msg/StringStamped",
    "marti_nav_msgs/msg/Route",
    "marti_nav_msgs/msg/RoutePosition",
    "marti_sensor_msgs/msg/Velocity",
    "marti_visualization_msgs/msg/TexturedMarker",
    "marti_visualization_msgs/msg/TexturedMarkerArray",
    "nav_msgs/msg/OccupancyGrid",
    "nav_msgs/msg/Odometry",
    "nav_msgs/msg/Path",
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/LaserScan",
    "sensor_msgs/msg/NavSatFix",
    "sensor_msgs/msg/PointCloud2",
    "std_msgs/msg/Empty",
    "std_msgs/msg/Float32",
    "std_msgs/msg/Float64",
    "std_msgs/msg/String",
    "stereo_msgs/msg/DisparityImage",
    "visualization_msgs/msg/Marker",
    "visualization_msgs/msg/MarkerArray"};
  return types;
}

/// What the names of this test's topics start with.  It is different each time,
/// because other tests and robots can have topics of the same types.
std::string Prefix()
{
  return "/display_topics_" + std::to_string(QCoreApplication::applicationPid()) + "/";
}

/// The topic published with @p type.
std::string TopicOf(const std::string & type)
{
  std::string topic = Prefix() + type;
  topic.erase(topic.find("/msg"), 4);
  return topic;
}

/// Every display in this package's library, so none has to be listed here.
class_loader::ClassLoader & Displays()
{
  static auto * loader = new class_loader::ClassLoader(MAPVIZ_PLUGINS_LIBRARY);
  return *loader;
}

std::vector<std::string> DisplayTypes()
{
  return Displays().getAvailableClasses<mapviz::MapvizPlugin>();
}

/// Mapviz provides the canvas through Initialize(), which also needs an OpenGL
/// context, so hand it over directly.
struct CanvasAccess : public mapviz::MapvizPlugin
{
  static void Set(mapviz::MapvizPlugin & plugin)
  {
    plugin.*(&CanvasAccess::canvas_) = g_canvas.get();
  }
};

std::shared_ptr<mapviz::MapvizPlugin> Create(const std::string & type)
{
  std::shared_ptr<mapviz::MapvizPlugin> plugin =
    Displays().createInstance<mapviz::MapvizPlugin>(type);
  plugin->SetNode(*g_node);
  CanvasAccess::Set(*plugin);
  return plugin;
}

/// The names of the buttons of @p plugin that select a topic.
std::vector<QString> TopicButtons(mapviz::MapvizPlugin & plugin)
{
  std::vector<QString> names;
  const auto buttons = plugin.GetConfigWidget(nullptr)->findChildren<QPushButton *>();
  for (const QPushButton * button : buttons) {
    const QString name = button->objectName();
    if (name.startsWith("select") && !name.endsWith("frame")) {
      names.push_back(name);
    }
  }
  return names;
}

/// Clicks @p button of @p plugin, runs @p choose with the dialog that opens, and
/// then closes the dialog with @p close.  The dialog only lists this test's topics.
void SelectTopic(
  mapviz::MapvizPlugin & plugin, const QString & button, QDialogButtonBox::StandardButton close,
  const std::function<void(QWidget &)> & choose)
{
  bool opened = false;
  QTimer::singleShot(
    0, g_canvas.get(), [&]() {
      QWidget * dialog = QApplication::activeModalWidget();
      ASSERT_NE(nullptr, dialog);
      opened = true;
      dialog->findChild<QLineEdit *>(QString("filterLineEdit"))->setText(
        QString::fromStdString(Prefix()));
      choose(*dialog);
      dialog->findChild<QDialogButtonBox *>()->button(close)->click();
    });
  plugin.GetConfigWidget(nullptr)->findChild<QPushButton *>(button)->click();
  // Otherwise the timer would outlive what it uses.
  QApplication::processEvents();
  EXPECT_TRUE(opened) << button.toStdString() << " opened no dialog";
}

std::vector<std::string> ListedTopics(const QWidget & dialog)
{
  const auto * list = dialog.findChild<QListWidget *>();
  std::vector<std::string> topics;
  for (int i = 0; i < list->count(); i++) {
    topics.push_back(list->item(i)->text().toStdString());
  }
  return topics;
}

std::string SavedConfig(mapviz::MapvizPlugin & plugin)
{
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;
  return emitter.c_str();
}

/// Whether one of the fields of @p plugin has @p text.
bool Shows(mapviz::MapvizPlugin & plugin, const std::string & text)
{
  const auto fields = plugin.GetConfigWidget(nullptr)->findChildren<QLineEdit *>();
  return std::any_of(
    fields.begin(), fields.end(), [&text](const QLineEdit * field) {
      return field->text().toStdString() == text;
    });
}

QSpinBox & Depth(const QWidget & dialog)
{
  return *dialog.findChild<QSpinBox *>(QString("depthSpinBox"));
}

QRadioButton & BestEffort(const QWidget & dialog)
{
  return *dialog.findChild<QRadioButton *>(QString("reliabilityBestEffortRadioButton"));
}
}  // namespace

class DisplayTopics : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    plugin_ = Create(GetParam());
    buttons_ = TopicButtons(*plugin_);
    if (buttons_.empty()) {
      GTEST_SKIP() << "It has no topic to select.";
    }
  }

  std::shared_ptr<mapviz::MapvizPlugin> plugin_;
  std::vector<QString> buttons_;
};

TEST_P(DisplayTopics, AreSubscribedToOnceTheyAreSelected)
{
  for (const QString & button : buttons_) {
    SCOPED_TRACE(button.toStdString());
    std::vector<std::string> topics;
    SelectTopic(
      *plugin_, button, QDialogButtonBox::Cancel,
      [&topics](QWidget & dialog) {topics = ListedTopics(dialog);});
    EXPECT_FALSE(topics.empty()) << "none of the topics has a type that it lists";

    for (const std::string & topic : topics) {
      SCOPED_TRACE(topic);
      SelectTopic(
        *plugin_, button, QDialogButtonBox::Ok, [&topic](QWidget & dialog) {
          auto * list = dialog.findChild<QListWidget *>();
          list->setCurrentItem(
            list->findItems(QString::fromStdString(topic), Qt::MatchExactly).front());
          BestEffort(dialog).click();
        });
      EXPECT_TRUE(Shows(*plugin_, topic));

      // Listing a type that the display can't subscribe to would leave it
      // waiting for messages, or subscribed with another type.
      std::vector<rclcpp::TopicEndpointInfo> subscriptions;
      EXPECT_TRUE(
        QTest::qWaitFor(
          [&]() {
            subscriptions = g_node->get_subscriptions_info_by_topic(topic);
            return !subscriptions.empty();
          }, 10000)) << "it didn't subscribe";
      for (const rclcpp::TopicEndpointInfo & subscription : subscriptions) {
        EXPECT_EQ(topic, TopicOf(subscription.topic_type()));
        EXPECT_EQ(rclcpp::ReliabilityPolicy::BestEffort, subscription.qos_profile().reliability());
      }
    }
  }
}

TEST_P(DisplayTopics, AreSavedWithTheirQos)
{
  for (const QString & button : buttons_) {
    SCOPED_TRACE(button.toStdString());
    std::string topic;
    SelectTopic(
      *plugin_, button, QDialogButtonBox::Ok, [&topic](QWidget & dialog) {
        topic = dialog.findChild<QListWidget *>()->currentItem()->text().toStdString();
        Depth(dialog).setValue(7);
        BestEffort(dialog).click();
      });

    const std::shared_ptr<mapviz::MapvizPlugin> loaded = Create(GetParam());
    loaded->LoadConfigPlugin(YAML::Load(SavedConfig(*plugin_)), "");
    EXPECT_TRUE(Shows(*loaded, topic));
    SelectTopic(
      *loaded, button, QDialogButtonBox::Cancel, [](QWidget & dialog) {
        EXPECT_EQ(7, Depth(dialog).value());
        EXPECT_TRUE(BestEffort(dialog).isChecked());
      });
  }
}

TEST_P(DisplayTopics, AreKeptWhenSelectingIsCanceled)
{
  for (const QString & button : buttons_) {
    SCOPED_TRACE(button.toStdString());
    const auto change = [](QWidget & dialog) {
        Depth(dialog).setValue(Depth(dialog).value() + 1);
        BestEffort(dialog).click();
      };
    const std::string before = SavedConfig(*plugin_);
    SelectTopic(*plugin_, button, QDialogButtonBox::Cancel, change);
    EXPECT_EQ(before, SavedConfig(*plugin_));

    SelectTopic(*plugin_, button, QDialogButtonBox::Ok, [](QWidget &) {});
    const std::string selected = SavedConfig(*plugin_);
    EXPECT_NE(before, selected);
    SelectTopic(*plugin_, button, QDialogButtonBox::Cancel, change);
    EXPECT_EQ(selected, SavedConfig(*plugin_));
  }
}

INSTANTIATE_TEST_SUITE_P(
  Displays, DisplayTopics, ::testing::ValuesIn(DisplayTypes()),
  [](const ::testing::TestParamInfo<std::string> & info) {
    return info.param.substr(info.param.rfind(':') + 1);
  });

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_display_topics");
  g_canvas = std::make_unique<QOpenGLWidget>();
  std::vector<rclcpp::GenericPublisher::SharedPtr> publishers;
  for (const std::string & type : PublishedTypes()) {
    publishers.push_back(g_node->create_generic_publisher(TopicOf(type), type, 1));
  }

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  publishers.clear();
  g_canvas.reset();
  g_node.reset();
  rclcpp::shutdown();
  return result;
}
