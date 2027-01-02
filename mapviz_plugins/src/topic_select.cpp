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

#include <mapviz_plugins/topic_select.hpp>

#include <QButtonGroup>
#include <QListWidget>
#include <QLineEdit>
#include <QSpinBox>
#include <QTimerEvent>
#include <QAbstractItemView>
#include <QListWidgetItem>
#include <QRadioButton>
#include <QString>
#include <Qt>

// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
//     * Neither the name of Southwest Research Institute® (SwRI®) nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL <COPYRIGHT HOLDER> BE LIABLE FOR ANY
// DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
// (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
// ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
// (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
//
// *****************************************************************************
#include <algorithm>
#include <cstddef>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>
// IWYU pragma: no_include <compare>

namespace mapviz_plugins
{
namespace
{
/// Checks the button for @p policy.  A policy that neither button stands for,
/// the system default, leaves both unchecked.
template<typename PolicyT>
void CheckPolicy(
  PolicyT policy, QRadioButton & button1, PolicyT policy1, QRadioButton & button2, PolicyT policy2)
{
  // Buttons that exclude each other can't be unchecked.
  QButtonGroup * group = button1.group();
  group->setExclusive(false);
  button1.setChecked(policy == policy1);
  button2.setChecked(policy == policy2);
  group->setExclusive(true);
  if (group->checkedButton() == nullptr) {
    const QString hint("The system default is used unless you choose one.");
    button1.setToolTip(hint);
    button2.setToolTip(hint);
  }
}

/// The policy of the checked button, or @p unchecked if neither is.
template<typename PolicyT>
PolicyT CheckedPolicy(
  PolicyT unchecked, const QRadioButton & button1, PolicyT policy1,
  const QRadioButton & button2, PolicyT policy2)
{
  return button1.isChecked() ? policy1 : button2.isChecked() ? policy2 : unchecked;
}
}  // namespace

std::pair<std::string, rmw_qos_profile_t> SelectTopicDialog::selectTopic(
  const mapviz::TopicSource & source,
  const std::string & datatype,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  std::vector<std::string> datatypes;
  datatypes.push_back(datatype);
  return selectTopic(source, datatypes, qos, parent);
}

std::pair<std::string, rmw_qos_profile_t> SelectTopicDialog::selectTopic(
  const mapviz::TopicSource & source,
  const std::string & datatype1,
  const std::string & datatype2,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  std::vector<std::string> datatypes;
  datatypes.push_back(datatype1);
  datatypes.push_back(datatype2);
  return selectTopic(source, datatypes, qos, parent);
}

std::pair<std::string, rmw_qos_profile_t> SelectTopicDialog::selectTopic(
  const mapviz::TopicSource & source,
  const std::vector<std::string> & datatypes,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  SelectTopicDialog dialog(source, qos, parent);
  dialog.allowMultipleTopics(false);
  dialog.setDatatypeFilter(datatypes);
  if (dialog.exec() == QDialog::Accepted) {
    return dialog.selectedTopic();
  } else {
    rmw_qos_profile_t default_profile = rmw_qos_profile_default;
    return std::pair<std::string, rmw_qos_profile_t>(
      std::string(),
      std::move(default_profile));
  }
}

std::pair<std::vector<std::string>, rmw_qos_profile_t> SelectTopicDialog::selectTopics(
  const mapviz::TopicSource & source,
  const std::string & datatype,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  std::vector<std::string> datatypes;
  datatypes.push_back(datatype);
  return selectTopics(source, datatypes, qos, parent);
}

std::pair<std::vector<std::string>, rmw_qos_profile_t> SelectTopicDialog::selectTopics(
  const mapviz::TopicSource & source,
  const std::string & datatype1,
  const std::string & datatype2,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  std::vector<std::string> datatypes;
  datatypes.push_back(datatype1);
  datatypes.push_back(datatype2);
  return selectTopics(source, datatypes, qos, parent);
}

std::pair<std::vector<std::string>, rmw_qos_profile_t> SelectTopicDialog::selectTopics(
  const mapviz::TopicSource & source,
  const std::vector<std::string> & datatypes,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
{
  SelectTopicDialog dialog(source, qos, parent);
  dialog.allowMultipleTopics(true);
  dialog.setDatatypeFilter(datatypes);
  if (dialog.exec() == QDialog::Accepted) {
    return dialog.selectedTopics();
  } else {
    rmw_qos_profile_t default_profile = rmw_qos_profile_default;
    std::vector<std::string> topics;
    return std::pair<std::vector<std::string>, rmw_qos_profile_t>(
      std::move(topics),
      std::move(default_profile));
  }
}

SelectTopicDialog::SelectTopicDialog(
  const mapviz::TopicSource & source,
  const rmw_qos_profile_t & qos,
  QWidget * parent)
: QDialog(parent),
  ui_(std::make_unique<Ui::TopicSelect>()),
  source_(source),
  qos_(qos)
{
  ui_->setupUi(this);

  // Make room for a depth outside the usual range, or it would be changed.
  const int depth = static_cast<int>(
    std::min<size_t>(qos.depth, std::numeric_limits<int>::max()));
  ui_->depthSpinBox->setMinimum(std::min(depth, ui_->depthSpinBox->minimum()));
  ui_->depthSpinBox->setMaximum(std::max(depth, ui_->depthSpinBox->maximum()));
  ui_->depthSpinBox->setValue(depth);

  CheckPolicy(
    qos.history,
    *ui_->historyKeepLastRadioButton, RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    *ui_->historyKeepAllRadioButton, RMW_QOS_POLICY_HISTORY_KEEP_ALL);
  CheckPolicy(
    qos.reliability,
    *ui_->reliabilityReliableRadioButton, RMW_QOS_POLICY_RELIABILITY_RELIABLE,
    *ui_->reliabilityBestEffortRadioButton, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  CheckPolicy(
    qos.durability,
    *ui_->durabilityTransientRadioButton, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
    *ui_->durabilityVolatileRadioButton, RMW_QOS_POLICY_DURABILITY_VOLATILE);

  connect(
    ui_->filterLineEdit,
    SIGNAL(textChanged(const QString&)),
    this,
    SLOT(updateDisplayedTopics()));

  fetch_topics_timer_id_ = startTimer(1000);
  fetchTopics();
}

void SelectTopicDialog::timerEvent(QTimerEvent * event)
{
  if (event->timerId() == fetch_topics_timer_id_) {
    fetchTopics();
  }
}

void SelectTopicDialog::closeEvent(QCloseEvent * event)
{
  // We don't need to keep querying the system
  killTimer(fetch_topics_timer_id_);
  QDialog::closeEvent(event);
}

void SelectTopicDialog::allowMultipleTopics(
  bool allow)
{
  if (allow) {
    ui_->topicList->setSelectionMode(QAbstractItemView::MultiSelection);
    // A click no longer deselects the topic that was selected to start with.
    ui_->topicList->clearSelection();
  } else {
    ui_->topicList->setSelectionMode(QAbstractItemView::SingleSelection);
  }
}

void SelectTopicDialog::setDatatypeFilter(
  const std::vector<std::string> & datatypes)
{
  allowed_datatypes_.clear();
  for (const auto & datatype : datatypes) {
    allowed_datatypes_.insert(datatype);
  }
  updateDisplayedTopics();
}

std::pair<std::string, rmw_qos_profile_t> SelectTopicDialog::selectedTopic() const
{
  auto [selection, qos] = selectedTopics();
  if (selection.empty()) {
    return std::pair<std::string, rmw_qos_profile_t>(
      std::string(),
      std::move(qos));
  } else {
    return std::pair<std::string, rmw_qos_profile_t>(
      std::move(selection.front()),
      std::move(qos));
  }
}

std::vector<std::string> SelectTopicDialog::selectedNames() const
{
  // From the list itself, because its order depends on the user's language.
  std::vector<std::string> names;
  for (int row = 0; row < ui_->topicList->count(); row++) {
    const QListWidgetItem * item = ui_->topicList->item(row);
    if (item->isSelected()) {
      names.push_back(item->text().toStdString());
    }
  }
  return names;
}

std::pair<std::vector<std::string>, rmw_qos_profile_t> SelectTopicDialog::selectedTopics() const
{
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.depth = static_cast<size_t>(ui_->depthSpinBox->value());
  qos.history = CheckedPolicy(
    qos_.history,
    *ui_->historyKeepLastRadioButton, RMW_QOS_POLICY_HISTORY_KEEP_LAST,
    *ui_->historyKeepAllRadioButton, RMW_QOS_POLICY_HISTORY_KEEP_ALL);
  qos.reliability = CheckedPolicy(
    qos_.reliability,
    *ui_->reliabilityReliableRadioButton, RMW_QOS_POLICY_RELIABILITY_RELIABLE,
    *ui_->reliabilityBestEffortRadioButton, RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  qos.durability = CheckedPolicy(
    qos_.durability,
    *ui_->durabilityTransientRadioButton, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL,
    *ui_->durabilityVolatileRadioButton, RMW_QOS_POLICY_DURABILITY_VOLATILE);

  return {selectedNames(), qos};
}

void SelectTopicDialog::fetchTopics()
{
  std::map<std::string, std::vector<std::string>> topics = source_.topics();
  // Keep what is selected, even if its publisher has just stopped.  The list
  // would select the topic next to it, which could then be accepted by mistake.
  for (const std::string & name : selectedNames()) {
    topics.emplace(name, known_topics_[name]);
  }
  known_topics_ = std::move(topics);
  updateDisplayedTopics();
}

std::vector<std::string> SelectTopicDialog::filterTopics(
  const std::map<std::string, std::vector<std::string>> & topics) const
{
  const QString topic_filter = ui_->filterLineEdit->text().trimmed();
  std::vector<std::string> filtered;

  for (auto const & topic : topics) {
    // Hidden topics are for ROS's own use, such as the copy of an image or point
    // cloud topic that Lyrical publishes as <topic>/_buf_cpu.
    if (topic.first.find("/_") != std::string::npos) {
      continue;
    }

    if (!allowed_datatypes_.empty()) {
      // Skip any topic names that don't contain allowed types
      bool missing_allowed_type = true;   // Assume the worst
      for (auto const & datatype : topic.second) {
        if (allowed_datatypes_.count(datatype) == 1) {
          missing_allowed_type = false;
          break;
        }
      }
      if (missing_allowed_type) {
        continue;
      }
    }

    QString topic_name = QString::fromStdString(topic.first);
    if (!topic_filter.isEmpty() &&
      !topic_name.contains(topic_filter, Qt::CaseInsensitive))
    {
      continue;
    }

    filtered.push_back(topic.first);
  }

  return filtered;
}

void SelectTopicDialog::updateDisplayedTopics()
{
  // It's more work to keep track of the additions and removals than to fill the
  // list again each time, but it allows Qt to keep the selection and the current
  // item across updates, which results in much less frustration for the user.
  QListWidget & list = *ui_->topicList;
  const std::vector<std::string> topics = filterTopics(known_topics_);
  std::set<std::string> added(topics.begin(), topics.end());
  for (int row = 0; row < list.count(); ) {
    const std::string name = list.item(row)->text().toStdString();
    if (added.erase(name) > 0) {
      row++;
    } else {
      RCLCPP_DEBUG(source_.logger, "Removing %s", name.c_str());
      delete list.takeItem(row);
    }
  }

  const bool was_empty = list.count() == 0;
  for (const std::string & name : added) {
    RCLCPP_DEBUG(source_.logger, "Inserting %s", name.c_str());
    list.addItem(QString::fromStdString(name));
  }
  if (was_empty && !added.empty() &&
    list.selectionMode() == QAbstractItemView::SingleSelection)
  {
    list.setCurrentRow(0);
  }
}
}  // namespace mapviz_plugins
