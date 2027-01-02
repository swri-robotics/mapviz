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
#include <QByteArray>
#include <QDialogButtonBox>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMetaObject>
#include <QObject>
#include <QPushButton>
#include <QRadioButton>
#include <QRect>
#include <QSpinBox>
#include <QString>
#include <QTest>
#include <QTimer>
#include <Qt>
#include <QtGlobal>
#include <QWidget>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <map>
#include <string>
#include <type_traits>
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

QListWidget & List(const SelectTopicDialog & dialog)
{
  return *dialog.findChild<QListWidget *>(QString("topicList"));
}

void Filter(const SelectTopicDialog & dialog, const char * text)
{
  dialog.findChild<QLineEdit *>(QString("filterLineEdit"))->setText(text);
}

/// Clicks @p topic in the list, as the user would.
void Click(const SelectTopicDialog & dialog, const std::string & topic)
{
  QListWidget & list = List(dialog);
  const auto items = list.findItems(QString::fromStdString(topic), Qt::MatchExactly);
  ASSERT_EQ(1, items.size()) << topic << " isn't listed";
  list.scrollToItem(items.front());
  QTest::mouseClick(
    list.viewport(), Qt::LeftButton, Qt::NoModifier,
    list.visualItemRect(items.front()).center());
}

using Topics = mapviz::TopicSource::NamesAndTypes;

/// A graph with the topics that @p topics has at the time.
mapviz::TopicSource Changing(const Topics & topics)
{
  return {
    [&topics]() {return topics;}, []() {return Topics{};},
    rclcpp::get_logger("test_topic_select")};
}

/// Has @p dialog ask for the topics again, as it does every second.
void Refresh(SelectTopicDialog & dialog)
{
  ASSERT_TRUE(QMetaObject::invokeMethod(&dialog, "fetchTopics", Qt::DirectConnection));
}

/// Runs @p choose once a dialog opens, and then clicks its @p button.  Call it
/// before what opens the dialog, which only returns once the dialog closes.
void WhenItOpens(
  QDialogButtonBox::StandardButton button, std::function<void(SelectTopicDialog &)> choose)
{
  QTimer::singleShot(
    0, qApp, [button, choose = std::move(choose)]() {
      auto * dialog = qobject_cast<SelectTopicDialog *>(QApplication::activeModalWidget());
      ASSERT_NE(nullptr, dialog);
      choose(*dialog);
      dialog->findChild<QDialogButtonBox *>()->button(button)->click();
    });
}

const char kPath[] = "nav_msgs/msg/Path";
const char kOdometry[] = "nav_msgs/msg/Odometry";
const char kImu[] = "sensor_msgs/msg/Imu";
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

TEST(SelectTopicDialog, SelectsTheTopicThatWasClicked)
{
  // The list is sorted by the rules of the user's language.  The dialog took
  // them to be in the order of their characters, and so clicking "/imu_data"
  // could select "/imu/data".
  const Topics topics = {
    {"/imu/data", {kImu}}, {"/imu_data", {kImu}}, {"/imu1", {kImu}}, {"/IMU", {kImu}},
    {"/imu10", {kImu}}, {"/imu2", {kImu}}, {"/imu__data", {kImu}}, {"/zed/imu", {kImu}},
    {"/Zed", {kImu}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.show();
  ASSERT_EQ(topics.size(), ListedTopics(dialog).size());
  for (const auto & topic : topics) {
    Click(dialog, topic.first);
    EXPECT_EQ(topic.first, dialog.selectedTopic().first);
    EXPECT_EQ(std::vector<std::string>{topic.first}, dialog.selectedTopics().first);
  }
}

TEST(SelectTopicDialog, SelectsSeveralTopics)
{
  const Topics topics = {
    {"/a/b", {kPath}}, {"/a_b", {kPath}}, {"/B", {kPath}}, {"/c", {kPath}}, {"/d", {kPath}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.allowMultipleTopics(true);
  dialog.show();
  // The first topic was selected along with the ones that were clicked.
  EXPECT_TRUE(dialog.selectedTopics().first.empty());

  const auto selected = [&dialog]() {
      std::vector<std::string> names = dialog.selectedTopics().first;
      std::sort(names.begin(), names.end());
      return names;
    };
  Click(dialog, "/d");
  Click(dialog, "/a_b");
  Click(dialog, "/B");
  EXPECT_EQ((std::vector<std::string>{"/B", "/a_b", "/d"}), selected());
  Click(dialog, "/d");
  EXPECT_EQ((std::vector<std::string>{"/B", "/a_b"}), selected());

  // Once only one is allowed, only one is selected.
  dialog.allowMultipleTopics(false);
  Click(dialog, "/c");
  EXPECT_EQ((std::vector<std::string>{"/c"}), selected());
}

TEST(SelectTopicDialog, DoesNotSelectOneOfSeveralTopicsByItself)
{
  Topics topics;
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.allowMultipleTopics(true);
  topics = {{"/a", {kPath}}, {"/b", {kPath}}};
  Refresh(dialog);
  EXPECT_EQ(2u, ListedTopics(dialog).size());
  EXPECT_TRUE(dialog.selectedTopics().first.empty());
}

TEST(SelectTopicDialog, SelectsTheFirstTopicOfTheAllowedTypes)
{
  // So that OK can be pressed right away if there's only one.
  Topics topics = {{"/a", {kOdometry}}, {"/b", {kOdometry}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.setDatatypeFilter({kPath});
  EXPECT_TRUE(ListedTopics(dialog).empty());
  EXPECT_EQ("", dialog.selectedTopic().first);
  EXPECT_TRUE(dialog.selectedTopics().first.empty());

  topics["/c"] = {kPath};
  Refresh(dialog);
  EXPECT_EQ("/c", dialog.selectedTopic().first);
}

TEST(SelectTopicDialog, ListsATopicWithSeveralTypes)
{
  const Topics topics = {
    {"/both", {kOdometry, kPath}}, {"/neither", {}}, {"/odom", {kOdometry}}, {"/path", {kPath}},
    {"/imu", {kImu}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.setDatatypeFilter({kPath});
  EXPECT_EQ((std::vector<std::string>{"/both", "/path"}), ListedTopics(dialog));
  dialog.setDatatypeFilter({kPath, kImu});
  EXPECT_EQ((std::vector<std::string>{"/both", "/imu", "/path"}), ListedTopics(dialog));
  // No types at all allows every type.
  dialog.setDatatypeFilter({});
  EXPECT_EQ(topics.size(), ListedTopics(dialog).size());
}

TEST(SelectTopicDialog, DoesNotListHiddenTopics)
{
  // On Lyrical, every point cloud and image was listed twice.
  const Topics topics = {
    {"/_hidden/path", {kPath}}, {"/path", {kPath}}, {"/path/_buf_cpu", {kPath}},
    {"/path_/b_", {kPath}}};
  const SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  std::vector<std::string> listed = ListedTopics(dialog);
  std::sort(listed.begin(), listed.end());
  EXPECT_EQ((std::vector<std::string>{"/path", "/path_/b_"}), listed);
}

TEST(SelectTopicDialog, KeepsTheSelectionWhenOtherTopicsComeAndGo)
{
  Topics topics = {{"/b", {kPath}}, {"/d", {kPath}}, {"/f", {kPath}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.show();
  Click(dialog, "/d");

  topics = {{"/a", {kPath}}, {"/c", {kPath}}, {"/d", {kPath}}, {"/e", {kPath}}};
  Refresh(dialog);
  EXPECT_EQ((std::vector<std::string>{"/a", "/c", "/d", "/e"}), ListedTopics(dialog));
  EXPECT_EQ("/d", dialog.selectedTopic().first);

  Filter(dialog, "D");
  EXPECT_EQ((std::vector<std::string>{"/d"}), ListedTopics(dialog));
  Filter(dialog, "");
  EXPECT_EQ(4u, ListedTopics(dialog).size());
  EXPECT_EQ("/d", dialog.selectedTopic().first);
}

TEST(SelectTopicDialog, KeepsTheSelectedTopicWhenItsPublisherStops)
{
  // The topic next to it was selected instead, so if a node restarted just
  // before OK was pressed, the display got a topic that nobody had chosen.
  Topics topics = {{"/a", {kPath}}, {"/b", {kPath}}, {"/c", {kPath}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.setDatatypeFilter({kPath});
  dialog.show();
  Click(dialog, "/b");
  topics.erase("/b");
  for (int i = 0; i < 2; i++) {
    Refresh(dialog);
    EXPECT_EQ("/b", dialog.selectedTopic().first);
    EXPECT_EQ((std::vector<std::string>{"/a", "/b", "/c"}), ListedTopics(dialog));
  }

  // It's removed once it isn't selected.
  Click(dialog, "/c");
  Refresh(dialog);
  EXPECT_EQ((std::vector<std::string>{"/a", "/c"}), ListedTopics(dialog));
  EXPECT_EQ("/c", dialog.selectedTopic().first);
}

TEST(SelectTopicDialog, FiltersByName)
{
  const Topics topics = {
    {"/Left/Path", {kPath}}, {"/left/odom", {kOdometry}}, {"/right/path", {kPath}}};
  SelectTopicDialog dialog(Changing(topics), rmw_qos_profile_default);
  dialog.setDatatypeFilter({kPath});
  Filter(dialog, "left");
  EXPECT_EQ((std::vector<std::string>{"/Left/Path"}), ListedTopics(dialog));
  Filter(dialog, "RIGHT/");
  EXPECT_EQ((std::vector<std::string>{"/right/path"}), ListedTopics(dialog));
  // It is now the only one that OK could mean.
  EXPECT_EQ("/right/path", dialog.selectedTopic().first);
  Filter(dialog, "nothing");
  EXPECT_TRUE(ListedTopics(dialog).empty());
  EXPECT_EQ("", dialog.selectedTopic().first);
  // No topic has a space, but a pasted name may have some around it, which hid
  // every topic.
  Filter(dialog, " /right/path\t");
  EXPECT_EQ((std::vector<std::string>{"/right/path"}), ListedTopics(dialog));
  Filter(dialog, "");
  EXPECT_EQ(2u, ListedTopics(dialog).size());
}

TEST(SelectTopicDialog, LooksForTopicsUntilItCloses)
{
  Topics topics;
  int queries = 0;
  mapviz::TopicSource source = Changing(topics);
  source.topics = [&topics, &queries]() {
      queries++;
      return topics;
    };
  SelectTopicDialog dialog(source, rmw_qos_profile_default);
  dialog.show();
  EXPECT_TRUE(ListedTopics(dialog).empty());
  topics["/late"] = {kPath};
  EXPECT_TRUE(QTest::qWaitFor([&dialog]() {return !ListedTopics(dialog).empty();}, 10000));
  EXPECT_EQ("/late", dialog.selectedTopic().first);

  dialog.close();
  queries = 0;
  QTest::qWait(1500);
  EXPECT_EQ(0, queries);
}

TEST(SelectTopicDialog, ReturnsWhatIsAccepted)
{
  const Topics topics = {
    {"/imu", {kImu}}, {"/odom", {kOdometry}}, {"/path", {kPath}}, {"/path2", {kPath}}};
  const mapviz::TopicSource source = Changing(topics);
  const rmw_qos_profile_t & qos = rmw_qos_profile_default;

  std::vector<std::string> listed;
  const auto choose = [&listed](const std::vector<std::string> & names) {
      return [&listed, names](SelectTopicDialog & dialog) {
               listed = ListedTopics(dialog);
               for (const std::string & name : names) {
                 Click(dialog, name);
               }
               dialog.findChild<QSpinBox *>(QString("depthSpinBox"))->setValue(42);
             };
    };
  const std::vector<std::string> paths = {"/path", "/path2"};
  const std::vector<std::string> paths_and_imu = {"/imu", "/path", "/path2"};

  WhenItOpens(QDialogButtonBox::Ok, choose({"/path2"}));
  auto one = SelectTopicDialog::selectTopic(source, kPath, qos);
  EXPECT_EQ("/path2", one.first);
  EXPECT_EQ(42u, one.second.depth);
  EXPECT_EQ(paths, listed);

  WhenItOpens(QDialogButtonBox::Ok, choose({"/imu"}));
  one = SelectTopicDialog::selectTopic(source, kPath, kImu, qos);
  EXPECT_EQ("/imu", one.first);
  EXPECT_EQ(42u, one.second.depth);
  EXPECT_EQ(paths_and_imu, listed);

  WhenItOpens(QDialogButtonBox::Ok, choose({"/path", "/path2"}));
  auto several = SelectTopicDialog::selectTopics(source, kPath, qos);
  EXPECT_EQ(paths, several.first);
  EXPECT_EQ(42u, several.second.depth);
  EXPECT_EQ(paths, listed);

  WhenItOpens(QDialogButtonBox::Ok, choose({"/path", "/imu"}));
  several = SelectTopicDialog::selectTopics(source, kPath, kImu, qos);
  EXPECT_EQ((std::vector<std::string>{"/imu", "/path"}), several.first);
  EXPECT_EQ(42u, several.second.depth);
  EXPECT_EQ(paths_and_imu, listed);
}

TEST(SelectTopicDialog, ReturnsNothingWhenItIsCanceled)
{
  const Topics topics = {{"/path", {kPath}}};
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.depth = 42;
  const auto select = [](SelectTopicDialog & dialog) {
      Click(dialog, "/path");
      EXPECT_EQ("/path", dialog.selectedTopic().first);
    };

  WhenItOpens(QDialogButtonBox::Cancel, select);
  const auto one = SelectTopicDialog::selectTopic(Changing(topics), kPath, qos);
  EXPECT_EQ("", one.first);
  EXPECT_TRUE(mapviz_plugins::qosEqual(rmw_qos_profile_default, one.second));

  WhenItOpens(QDialogButtonBox::Cancel, select);
  const auto several = SelectTopicDialog::selectTopics(Changing(topics), kPath, qos);
  EXPECT_TRUE(several.first.empty());
  EXPECT_TRUE(mapviz_plugins::qosEqual(rmw_qos_profile_default, several.second));
}

int main(int argc, char ** argv)
{
  // The dialog sorts topics by the rules of the user's language.  CI has none,
  // and so sorts them by their characters.
  qputenv("LC_ALL", "en_US.UTF-8");

  // Dialogs need a QApplication.  The test runs headless; see the ENV set on
  // this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
