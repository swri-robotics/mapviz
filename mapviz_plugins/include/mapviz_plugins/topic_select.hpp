// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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
#ifndef MAPVIZ_PLUGINS__TOPIC_SELECT_HPP_
#define MAPVIZ_PLUGINS__TOPIC_SELECT_HPP_

#include <QDialog>
#include <QObject>
#include <QWidget>

#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/topic_source.hpp>
#include <rclcpp/rclcpp.hpp>
#include "ui_topicselect.h"  // NOLINT(build/include_subdir)

namespace mapviz_plugins
{
inline bool qosEqual(const rmw_qos_profile_t & lhs, const rmw_qos_profile_t & rhs)
{
  if (lhs.depth != rhs.depth) {return false;}
  if (lhs.history != rhs.history) {return false;}
  if (lhs.durability != rhs.durability) {return false;}
  if (lhs.reliability != rhs.reliability) {return false;}
  return true;
}

/**
 * Provides a dialog for the user to select one or more topics.
 * Several static functions are provided that can be used instead of
 * instantiating the class directly.
 */
class SelectTopicDialog : public QDialog
{
  Q_OBJECT

public:
  /**
   * Present the user with a dialog to select a single topic and configure
   * QoS settings.  This is convenience wrapper for the common case where
   * only one datatype is allowed.
   *
   * If the user cancels the selection or doesn't make a valid
   * selection, the topic will be empty and the QoS will be the RMW default.
   */
  static std::pair<std::string, rmw_qos_profile_t> selectTopic(
    const mapviz::TopicSource & source,
    const std::string & datatype,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Present the user with a dialog to select a single topic and configure QoS
   * settings. This is a convenience wrapper for the common case where two
   * datatypes are allowed.
   *
   * If the user cancels the selection or doesn't make a valid
   * selection, the topic and datatype fields of the returned topic
   * info will be empty, and the QoS will be the RMW defaults.
   */
  static std::pair<std::string, rmw_qos_profile_t> selectTopic(
    const mapviz::TopicSource & source,
    const std::string & datatype1,
    const std::string & datatype2,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Present the user with a dialog to select a single topic and configure QoS
   * settings.
   *
   * If the user cancels the selection or doesn't make a valid
   * selection, the topic will be an empty string the QoS will be RMW defaults.
   */
  static std::pair<std::string, rmw_qos_profile_t> selectTopic(
    const mapviz::TopicSource & source,
    const std::vector<std::string> & datatypes,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Present the user with a dialog to select a multiple topics and configure QoS
   * settings.  This is a convenience wrapper for the common case where only one
   * datatype is allowed.
   *
   * If the user cancels the selection or doesn't make a valid selection, the
   * returned vector will be empty, and the QoS will be the RMW default.
   */
  static std::pair<std::vector<std::string>, rmw_qos_profile_t> selectTopics(
    const mapviz::TopicSource & source,
    const std::string & datatype,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Present the user with a dialog to select a multiple topics and configure QoS.
   * This is a convenience wrapper for the common case where two datatypes are
   * allowed.
   *
   * If the user cancels the selection or doesn't make a valid
   * selection, the returned vector will be empty and the QoS will be
   * the RMW default.
   */
  static std::pair<std::vector<std::string>, rmw_qos_profile_t> selectTopics(
    const mapviz::TopicSource & source,
    const std::string & datatype1,
    const std::string & datatype2,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Present the user with a dialog to select a multiple topics and configure
   * QoS settings..
   *
   * If the user cancels the selection or doesn't make a valid
   * selection, the returned vector will be empty and the QoS will be the
   * RMW defaults.
   */
  static std::pair<std::vector<std::string>, rmw_qos_profile_t> selectTopics(
    const mapviz::TopicSource & source,
    const std::vector<std::string> & datatypes,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Constructor for the SelectTopicDialog.
   */
  explicit SelectTopicDialog(
    const mapviz::TopicSource & source,
    const rmw_qos_profile_t & qos,
    QWidget * parent = nullptr);

  /**
   * Choose whether the user can select one (allow=false) or multiple
   * (allow=true) topics.  The default is false.
   */
  void allowMultipleTopics(bool allow);

  /**
   * Set a datatype filter to limit displayed topics based on their
   * types.  If the vector is empty (default), the dialog will display
   * all available topics.  Hidden topics, which have a part that starts with
   * an underscore, are never displayed.
   */
  void setDatatypeFilter(const std::vector<std::string> & datatypes);

  /**
   * Returns the currently selected topic and QoS profile. If multiple
   * topics are allowed, this will only return the first selected element.
   * If there is no selection, the topic name is empty.
   */
  std::pair<std::string, rmw_qos_profile_t> selectedTopic() const;
  /**
   * Returns the currently selected topics, in the order they're listed, and
   * the QoS settings.  If there is no selection, the vector is empty.
   */
  std::pair<std::vector<std::string>, rmw_qos_profile_t> selectedTopics() const;

private:
  /// The names of the selected topics, in the order they're listed.
  std::vector<std::string> selectedNames() const;

  void timerEvent(QTimerEvent *) override;
  void closeEvent(QCloseEvent *) override;

  std::vector<std::string> filterTopics(
    const std::map<std::string, std::vector<std::string>> &) const;

private Q_SLOTS:
  void fetchTopics();
  void updateDisplayedTopics();

private:
  std::set<std::string> allowed_datatypes_;
  std::map<std::string, std::vector<std::string>> known_topics_;

  int fetch_topics_timer_id_;
  std::unique_ptr<Ui::TopicSelect> ui_;

  mapviz::TopicSource source_;
  /// The QoS the dialog was opened with.  It may have settings that the dialog
  /// can't show, such as a system default, which are kept until they're changed.
  rmw_qos_profile_t qos_;
};  // class SelectTopicDialog
}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__TOPIC_SELECT_HPP_
