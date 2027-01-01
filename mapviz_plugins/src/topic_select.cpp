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
#include <QItemSelectionModel>
#include <QListWidgetItem>
#include <QModelIndex>
#include <QModelIndexList>
#include <QRadioButton>
#include <QString>
#include <Qt>
#include <QtGlobal>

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
#include <iterator>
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

std::pair<std::vector<std::string>, rmw_qos_profile_t> SelectTopicDialog::selectedTopics() const
{
  QModelIndexList qt_selection = ui_->topicList->selectionModel()->selectedIndexes();

  std::vector<std::string> selection;
  selection.resize(qt_selection.size());
  for (int i = 0; i < qt_selection.size(); i++) {
    if (!qt_selection[i].isValid()) {
      continue;
    }

    int row = qt_selection[i].row();
    if (row < 0 || static_cast<size_t>(row) >= displayed_topics_.size()) {
      continue;
    }

    selection[i] = displayed_topics_[row];
  }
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

  auto ret_value = std::pair<std::vector<std::string>, rmw_qos_profile_t>(
    std::move(selection),
    std::move(qos));

  return ret_value;
}

void SelectTopicDialog::fetchTopics()
{
  known_topics_ = source_.topics();
  updateDisplayedTopics();
}

std::vector<std::string> SelectTopicDialog::filterTopics(
  const std::map<std::string, std::vector<std::string>> & topics) const
{
  QString topic_filter = ui_->filterLineEdit->text();
  std::vector<std::string> filtered;

  for (auto const & topic : topics) {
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
  std::vector<std::string> next_displayed_topics = filterTopics(known_topics_);

  // It's a lot more work to keep track of the additions/removals like
  // this compared to resetting the QListWidget's items each time, but
  // it allows Qt to properly track the selection and current items
  // across updates, which results in much less frustration for the user.

  displayed_topics_.clear();
  std::set<std::string> prev_names;

  for (int i = 0; i < ui_->topicList->count(); i++) {
    prev_names.insert(ui_->topicList->item(i)->text().toStdString());
    displayed_topics_.push_back(ui_->topicList->item(i)->text().toStdString());
  }
  std::set<std::string> next_names;
  for (const auto & next_displayed_topic : next_displayed_topics) {
    next_names.insert(next_displayed_topic);
  }

  std::set<std::string> added_names;
  std::set_difference(
    next_names.begin(), next_names.end(),
    prev_names.begin(), prev_names.end(),
    std::inserter(added_names, added_names.end()));

  std::set<std::string> removed_names;
  std::set_difference(
    prev_names.begin(), prev_names.end(),
    next_names.begin(), next_names.end(),
    std::inserter(removed_names, removed_names.end()));

  // Remove all the removed names
  size_t removed = 0;
  for (size_t i = 0; i < displayed_topics_.size(); i++) {
    if (removed_names.count(displayed_topics_[i]) == 0) {
      continue;
    }
    RCLCPP_DEBUG(source_.logger, "Removing %s", displayed_topics_[i].c_str());

    QListWidgetItem * item = ui_->topicList->takeItem(i - removed);
    delete item;
    removed++;
  }

  // Now we can add the new items.
  for (size_t i = 0; i < next_displayed_topics.size(); i++) {
    if (added_names.count(next_displayed_topics[i]) == 0) {
      continue;
    }

    ui_->topicList->insertItem(i, QString::fromStdString(next_displayed_topics[i]));
    RCLCPP_DEBUG(source_.logger, "Inserting %s", next_displayed_topics[i].c_str());
    if (ui_->topicList->count() == 1) {
      ui_->topicList->setCurrentRow(0);
    }
  }

  displayed_topics_.swap(next_displayed_topics);
}
}  // namespace mapviz_plugins
