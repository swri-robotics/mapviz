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

#include <mapviz/select_service_dialog.hpp>

#include <QDebug>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMessageBox>
#include <QObject>
#include <QPushButton>
#include <QString>
#include <QThread>
#include <QTimerEvent>
#include <QVBoxLayout>
#include <Qt>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <map>
#include <new>
#include <set>
#include <string>
#include <vector>

#include <mapviz/topic_source.hpp>
// IWYU pragma: no_include <compare>

namespace mapviz
{
namespace
{
/// How long closing the dialog waits for a fetch, in milliseconds.
constexpr unsigned int kFetchWaitMs = 500;

/**
 * Deletes @p thread, or if it is still running, has it delete itself once it
 * finishes.  Deleting a running QThread ends the program, and so can forcing
 * one to stop.  The thread only uses its own copies of what it was given, so it
 * can outlive the dialog.
 */
void ReleaseThread(ServiceUpdaterThread * thread)
{
  if (thread->wait(kFetchWaitMs)) {
    delete thread;
    return;
  }
  // Otherwise the dialog deletes it along with its other children.
  thread->setParent(nullptr);
  QObject::connect(thread, &QThread::finished, thread, &QObject::deleteLater);
  if (thread->isFinished()) {
    // It finished before it was connected.
    thread->deleteLater();
  }
}
}  // namespace

void ServiceUpdaterThread::run()
{
  // An exception that leaves the thread would end the program.
  std::map<std::string, std::vector<std::string>> service_map;
  try {
    service_map = services_();
  } catch (const std::exception & e) {
    Q_EMIT fetchingFailed(QString("Unable to list the services: ") + e.what());
    return;
  } catch (...) {
    Q_EMIT fetchingFailed("Unable to list the services.");
    return;
  }

  if (allowed_datatype_.empty()) {
    std::vector<std::string> service_list;
    for (auto const & service : service_map) {
      service_list.push_back(service.first);
    }
    Q_EMIT servicesFetched(service_list, QString::fromStdString(allowed_datatype_));
  } else {
    std::vector<std::string> service_list;
    for (auto const & service : service_map) {
      if (std::find(
          service.second.begin(),
          service.second.end(),
          allowed_datatype_) != service.second.end())
      {
        service_list.push_back(service.first);
      }
    }
    Q_EMIT servicesFetched(service_list, QString::fromStdString(allowed_datatype_));
  }
}

std::string SelectServiceDialog::selectService(
  const TopicSource & source,
  const std::string & datatype,
  QWidget * parent)
{
  SelectServiceDialog dialog(source, datatype, parent);
  dialog.setDatatypeFilter(datatype);
  if (dialog.exec() == QDialog::Accepted) {
    return dialog.selectedService();
  } else {
    return "";
  }
}

SelectServiceDialog::SelectServiceDialog(
  const TopicSource & source,
  const std::string & datatype,
  QWidget * parent)
: QDialog(parent)
  , source_(source)
  , allowed_datatype_(datatype)
  , cancel_button_(new QPushButton("&Cancel"))
  , list_widget_(new QListWidget())
  , name_filter_(new QLineEdit())
  , ok_button_(new QPushButton("&Ok"))
{
  QHBoxLayout * filter_box = new QHBoxLayout();
  filter_box->addWidget(new QLabel("Filter:"));
  filter_box->addWidget(name_filter_);

  QHBoxLayout * button_box = new QHBoxLayout();
  button_box->addStretch(1);
  button_box->addWidget(cancel_button_);
  button_box->addWidget(ok_button_);

  QVBoxLayout * vbox = new QVBoxLayout();
  vbox->addWidget(list_widget_);
  vbox->addLayout(filter_box);
  vbox->addLayout(button_box);
  setLayout(vbox);

  // This is ugly, but necessary in order to be able to send a std::vector<std::string>
  // via a queued signal/slot connection.
  qRegisterMetaType<ServiceStringVector>("ServiceStringVector");

  connect(
    ok_button_, SIGNAL(clicked(bool)),
    this, SLOT(accept()));
  connect(
    cancel_button_, SIGNAL(clicked(bool)),
    this, SLOT(reject()));
  connect(
    name_filter_, SIGNAL(textChanged(const QString&)),
    this, SLOT(updateDisplayedServices()));

  ok_button_->setDefault(true);

  setWindowTitle("Select service...");

  fetch_services_timer_id_ = startTimer(5000);
  fetchServices();
}

// Releases worker_thread_; see ReleaseThread().
SelectServiceDialog::~SelectServiceDialog() = default;

void SelectServiceDialog::fetchServices()
{
  // If we don't currently have a worker thread or the previous one has
  // finished, start a new one.
  if (!worker_thread_ || worker_thread_->isFinished()) {
    worker_thread_.reset(
      new ServiceUpdaterThread(source_.services, allowed_datatype_, this), ReleaseThread);
    QObject::connect(
      worker_thread_.get(), &ServiceUpdaterThread::servicesFetched,
      this, &SelectServiceDialog::updateKnownServices);
    QObject::connect(
      worker_thread_.get(),
      SIGNAL(fetchingFailed(const QString)),
      this,
      SLOT(displayUpdateError(const QString)));
    worker_thread_->start();
  }
}

void SelectServiceDialog::updateKnownServices(ServiceStringVector services, QString datatype)
{
  if (datatype.toStdString() != allowed_datatype_) {
    // Fetched before the type filter changed.  The thread has sent its
    // results and is finishing, so fetch again for the new type.
    if (worker_thread_) {
      worker_thread_->wait();
    }
    fetchServices();
    return;
  }
  known_services_ = services;
  updateDisplayedServices();
}

void SelectServiceDialog::displayUpdateError(const QString & error_msg)
{
  killTimer(fetch_services_timer_id_);
  // closeEvent() also stops the timer, and Qt warns when one is stopped twice.
  fetch_services_timer_id_ = 0;
  QMessageBox mbox(this->parentWidget());
  mbox.setIcon(QMessageBox::Warning);
  mbox.setText(error_msg);
  mbox.exec();
}

std::vector<std::string> SelectServiceDialog::filterServices()
{
  std::vector<std::string> filtered_services;

  QString filter_text = name_filter_->text();

  for (const std::string & service : known_services_) {
    if (QString::fromStdString(service).contains(filter_text, Qt::CaseInsensitive)) {
      filtered_services.push_back(service);
    }
  }

  return filtered_services;
}

void SelectServiceDialog::updateDisplayedServices()
{
  std::vector<std::string> next_displayed_services = filterServices();

  // It's a lot more work to keep track of the additions/removals like
  // this compared to resetting the QListWidget's items each time, but
  // it allows Qt to properly track the selection and current items
  // across updates, which results in much less frustration for the user.

  std::set<std::string> prev_names;
  for (const auto & displayed_service : displayed_services_) {
    prev_names.insert(displayed_service);
  }

  std::set<std::string> next_names;
  for (const auto & next_displayed_service : next_displayed_services) {
    next_names.insert(next_displayed_service);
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
  for (size_t i = 0; i < displayed_services_.size(); i++) {
    if (removed_names.count(displayed_services_[i]) == 0) {
      continue;
    }

    QListWidgetItem * item = list_widget_->takeItem(i - removed);
    delete item;
    removed++;
  }

  // Now we can add the new items.
  for (size_t i = 0; i < next_displayed_services.size(); i++) {
    if (added_names.count(next_displayed_services[i]) == 0) {
      continue;
    }

    list_widget_->insertItem(i, QString::fromStdString(next_displayed_services[i]));
    if (list_widget_->count() == 1) {
      list_widget_->setCurrentRow(0);
    }
  }

  displayed_services_.swap(next_displayed_services);
}

void SelectServiceDialog::setDatatypeFilter(const std::string & datatype)
{
  if (datatype != allowed_datatype_) {
    allowed_datatype_ = datatype;
    // The services found so far are of the old type.
    known_services_.clear();
    fetchServices();
  }
  updateDisplayedServices();
}

std::string SelectServiceDialog::selectedService() const
{
  // Not the current item, which stays current when it is deselected.
  const QList<QListWidgetItem *> selection = list_widget_->selectedItems();
  if (!selection.isEmpty()) {
    const int row = list_widget_->row(selection.first());
    if (row >= 0 && static_cast<size_t>(row) < displayed_services_.size()) {
      return displayed_services_[row];
    }
  }

  return "";
}

void SelectServiceDialog::timerEvent(QTimerEvent * event)
{
  if (event->timerId() == fetch_services_timer_id_) {
    fetchServices();
  }
}

void SelectServiceDialog::closeEvent(QCloseEvent * event)
{
  // We don't need to keep making requests from the ROS master.
  killTimer(fetch_services_timer_id_);
  fetch_services_timer_id_ = 0;
  QDialog::closeEvent(event);
}
}   // namespace mapviz
