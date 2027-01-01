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
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QRadioButton>
#include <QSpinBox>
#include <QString>

#include <cstddef>
#include <functional>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/topic_source.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <rclcpp/rclcpp.hpp>

using mapviz_plugins::SelectTopicDialog;

namespace
{
/// A graph with a few topics and a service.  Counts how often the services are
/// asked for.
mapviz::TopicSource Source(int * service_queries = nullptr)
{
  return {
    []() {
      return mapviz::TopicSource::NamesAndTypes{
        {"/b/path", {"nav_msgs/msg/Path"}}, {"/a/path", {"nav_msgs/msg/Path"}},
        {"/odom", {"nav_msgs/msg/Odometry"}}};
    },
    [service_queries]() {
      if (service_queries != nullptr) {
        (*service_queries)++;
      }
      return mapviz::TopicSource::NamesAndTypes{{"/plan", {"nav_msgs/srv/GetPlan"}}};
    },
    rclcpp::get_logger("test_topic_select")};
}

std::vector<std::string> ListedTopics(const SelectTopicDialog & dialog)
{
  const auto * list = dialog.findChild<QListWidget *>(QString("topicList"));
  std::vector<std::string> topics;
  for (int i = 0; i < list->count(); i++) {
    topics.push_back(list->item(i)->text().toStdString());
  }
  return topics;
}

/// The QoS that accepting @p dialog gives.
rmw_qos_profile_t ChosenQos(const SelectTopicDialog & dialog)
{
  return dialog.selectedTopic().second;
}

QRadioButton & Button(const SelectTopicDialog & dialog, const char * name)
{
  return *dialog.findChild<QRadioButton *>(QString(name));
}
}  // namespace

TEST(SelectTopicDialog, ListsTheTopicsOfTheAllowedTypes)
{
  SelectTopicDialog dialog(Source(), rmw_qos_profile_default);
  dialog.setDatatypeFilter({"nav_msgs/msg/Path"});
  EXPECT_EQ((std::vector<std::string>{"/a/path", "/b/path"}), ListedTopics(dialog));
  EXPECT_EQ("/a/path", dialog.selectedTopic().first);

  dialog.findChild<QLineEdit *>(QString("filterLineEdit"))->setText("B/");
  EXPECT_EQ((std::vector<std::string>{"/b/path"}), ListedTopics(dialog));
}

TEST(SelectTopicDialog, DoesNotAskForServices)
{
  // They were asked for every second, on the GUI thread, and never shown
  // (#1266).
  int service_queries = 0;
  const SelectTopicDialog dialog(Source(&service_queries), rmw_qos_profile_default);
  EXPECT_EQ(0, service_queries);
  EXPECT_EQ((std::vector<std::string>{"/a/path", "/b/path", "/odom"}), ListedTopics(dialog));
}

TEST(SelectTopicDialog, KeepsTheDepthItWasGiven)
{
  // A depth above 100 became 100, and the system default, 0, became 1.
  for (const size_t depth : {0, 1, 100, 500, 10000, 2000000}) {
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.depth = depth;
    const SelectTopicDialog dialog(Source(), qos);
    EXPECT_EQ(depth, ChosenQos(dialog).depth);
  }
}

TEST(SelectTopicDialog, KeepsThePoliciesItWasGiven)
{
  // A system default became "keep all", "best effort" or "volatile".
  for (const auto history : {
    RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT, RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    RMW_QOS_POLICY_HISTORY_KEEP_ALL})
  {
    for (const auto reliability : {
      RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT, RMW_QOS_POLICY_RELIABILITY_RELIABLE,
      RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT})
    {
      for (const auto durability : {
        RMW_QOS_POLICY_DURABILITY_SYSTEM_DEFAULT, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
        RMW_QOS_POLICY_DURABILITY_VOLATILE})
      {
        rmw_qos_profile_t qos = rmw_qos_profile_default;
        qos.history = history;
        qos.reliability = reliability;
        qos.durability = durability;
        const SelectTopicDialog dialog(Source(), qos);
        EXPECT_TRUE(mapviz_plugins::qosEqual(qos, ChosenQos(dialog)))
          << "history " << history << ", reliability " << reliability << ", durability " <<
          durability;
      }
    }
  }
}

TEST(SelectTopicDialog, ReplacesASystemDefaultWithWhatIsChosen)
{
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.history = RMW_QOS_POLICY_HISTORY_SYSTEM_DEFAULT;
  qos.reliability = RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT;
  const SelectTopicDialog dialog(Source(), qos);
  EXPECT_FALSE(Button(dialog, "historyKeepLastRadioButton").isChecked());
  EXPECT_FALSE(Button(dialog, "historyKeepAllRadioButton").isChecked());

  Button(dialog, "historyKeepAllRadioButton").click();
  EXPECT_EQ(RMW_QOS_POLICY_HISTORY_KEEP_ALL, ChosenQos(dialog).history);
  // Only one of the two can be chosen.
  Button(dialog, "historyKeepLastRadioButton").click();
  EXPECT_FALSE(Button(dialog, "historyKeepAllRadioButton").isChecked());
  EXPECT_EQ(RMW_QOS_POLICY_HISTORY_KEEP_LAST, ChosenQos(dialog).history);
  EXPECT_EQ(RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT, ChosenQos(dialog).reliability);

  dialog.findChild<QSpinBox *>(QString("depthSpinBox"))->setValue(7);
  EXPECT_EQ(7u, ChosenQos(dialog).depth);
}

int main(int argc, char ** argv)
{
  // Dialogs need a QApplication.  The test runs headless; see the ENV set on
  // this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
