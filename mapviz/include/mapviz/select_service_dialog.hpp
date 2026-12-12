// *****************************************************************************
//
// Copyright (c) 2015, Southwest Research Institute® (SwRI®)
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

#ifndef MAPVIZ__SELECT_SERVICE_DIALOG_HPP_
#define MAPVIZ__SELECT_SERVICE_DIALOG_HPP_

#include <QByteArray>
#include <QCloseEvent>  // IWYU pragma: keep
#include <QDialog>
#include <QMetaType>
#include <QObject>
#include <QPushButton>
#include <QString>
#include <QThread>
#include <QTimerEvent>  // IWYU pragma: keep
#include <QWidget>
#include <QtGlobal>

#include <algorithm>  // IWYU pragma: keep
#include <functional>
#include <memory>
#include <set>  // IWYU pragma: keep
#include <string>
#include <utility>
#include <vector>

#include <mapviz/topic_source.hpp>

QT_BEGIN_NAMESPACE
class QLineEdit;
class QListWidget;
QT_END_NAMESPACE

// This is ugly, but necessary in order to be able to send a std::vector<std::string>
// via a queued signal/slot connection.
typedef std::vector<std::string> ServiceStringVector;
Q_DECLARE_METATYPE(ServiceStringVector)

namespace mapviz
{
/**
 * Enumerating services requires making a remote service call; doing this in the GUI thread
 * could cause Mapviz to block and become unresponsive, so it is offloaded to another thread.
 */
class ServiceUpdaterThread : public QThread
{
  Q_OBJECT

public:
  ServiceUpdaterThread(
    std::function<TopicSource::NamesAndTypes()> services,
    std::string allowed_datatype,
    QObject * parent)
  : QThread(parent),
    services_(std::move(services)),
    allowed_datatype_(std::move(allowed_datatype))
  {
  }
  void run() override;

Q_SIGNALS:
  /// @p datatype is the type the services were fetched for.
  void servicesFetched(ServiceStringVector services, QString datatype);
  void fetchingFailed(const QString error_msg);

private:
  std::function<TopicSource::NamesAndTypes()> services_;
  // A copy: the dialog changes its own on the GUI thread while this runs.
  const std::string allowed_datatype_;
};

/**
 * Provides a dialog that the user can use to either list all known ROS services
 * or all ROS services that handle a particular type.
 */
class SelectServiceDialog : public QDialog
{
  Q_OBJECT

public:
  /**
   * Convenience function for creating a dialog that will prompt the user to select
   * a service and then return the value.  If no service was selected, the returned
   * value will be empty.
   * @param[in] source Graph discovery access; see MapvizPlugin::TopicSource().
   * @param[in] datatype The type of service to search for; if empty, it will show
   *                     the user a list of all services.
   * @param[in] parent The dialog's parent widget.
   * @return The name of the selected service, or an empty string if there was none.
   */
  static std::string selectService(
    const TopicSource & source, const std::string & datatype, QWidget * parent = 0);

  /**
   * Constructs a new SelectServiceDialog and automatically starts a timer that
   * will refresh the list of services every 5 seconds.
   * @param[in] datatype The type of service to search for; if empty, it will show
   *                     the user a list of all services.
   * @param[in] parent The dialog's parent widget.
   */
  explicit SelectServiceDialog(
    const TopicSource & source,
    const std::string & datatype = "",
    QWidget * parent = nullptr);
  ~SelectServiceDialog() override;

  /**
   * Set a datatype filter to limit displayed topics based on their
   * types.  If the vector is empty (default), the dialog will display
   * all available topics.
   * @param[in] datatype The type of service to search for.
   */
  void setDatatypeFilter(const std::string & datatype);

  /**
   * Gets the service the user had selected, or an empty string if there was
   * none.
   * @return The selected service.
   */
  std::string selectedService() const;

private Q_SLOTS:
  /**
   * If no worker thread is currently active, this will start a worker thread
   * that will fetch all of the services matching the known data type.
   */
  void fetchServices();
  /**
   * Updates the list of services displayed to the user based on the list
   * of known services and the current filter value.
   */
  void updateDisplayedServices();
  /**
   * Sets our list of known services, unless they were fetched for a type
   * other than the one now selected.
   */
  void updateKnownServices(ServiceStringVector services, QString datatype);
  /**
   * Displays a message box indicating that there was an error and stops our
   * update timer.
   */
  void displayUpdateError(const QString &);

private:
  std::vector<std::string> filterServices();
  void timerEvent(QTimerEvent *) override;
  void closeEvent(QCloseEvent *) override;

  TopicSource source_;

  std::string allowed_datatype_;
  std::vector<std::string> displayed_services_;
  std::vector<std::string> known_services_;

  int fetch_services_timer_id_;

  QPushButton * cancel_button_;
  QListWidget * list_widget_;
  QLineEdit * name_filter_;
  QPushButton * ok_button_;
  std::shared_ptr<ServiceUpdaterThread> worker_thread_;
};
}   //  namespace mapviz

#endif   //  MAPVIZ__SELECT_SERVICE_DIALOG_HPP_
