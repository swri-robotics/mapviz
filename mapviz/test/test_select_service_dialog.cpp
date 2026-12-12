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

#include <gtest/gtest.h>
#include <QApplication>
#include <QList>
#include <QListWidget>
#include <QListWidgetItem>
#include <QString>
#include <QStringList>
#include <QtGlobal>

#include <chrono>
#include <functional>
#include <future>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <mapviz/select_service_dialog.hpp>
#include <mapviz/topic_source.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
/// Two services of different types.  The list is only returned once
/// @p release is ready, so a test can change the dialog while a fetch runs.
mapviz::TopicSource Source(std::shared_future<void> release)
{
  mapviz::TopicSource source{
    nullptr,
    [release]() {
      release.wait();
      return mapviz::TopicSource::NamesAndTypes{
        {"/a", {"pkg/srv/A"}},
        {"/b", {"pkg/srv/B"}}};
    },
    rclcpp::get_logger("test_select_service_dialog")};
  return source;
}

QStringList Shown(const mapviz::SelectServiceDialog & dialog)
{
  QStringList shown;
  const auto * list = dialog.findChild<QListWidget *>();
  for (int i = 0; list != nullptr && i < list->count(); i++) {
    shown.append(list->item(i)->text());
  }
  return shown;
}

/// Runs the event loop until @p done, or for at most two seconds.
bool WaitFor(const std::function<bool()> & done)
{
  for (int tries = 0; tries < 400; tries++) {
    if (done()) {
      return true;
    }
    QApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return done();
}
}  // namespace

TEST(SelectServiceDialog, ShowsServicesOfTheType)
{
  std::promise<void> release;
  release.set_value();
  mapviz::SelectServiceDialog dialog(Source(release.get_future().share()), "pkg/srv/A");
  EXPECT_TRUE(WaitFor([&]() {return Shown(dialog) == QStringList{"/a"};}));
}

TEST(SelectServiceDialog, ShowsTheNewTypeWhenItChangesDuringAFetch)
{
  // The fetch that starts with the dialog waits, so the filter changes while
  // it runs.  The thread used to read the dialog's string as it changed
  // (#1024); its results are now for the type it started with, and are
  // replaced by a fetch for the new one.
  std::promise<void> release;
  mapviz::SelectServiceDialog dialog(Source(release.get_future().share()), "pkg/srv/A");
  dialog.setDatatypeFilter("pkg/srv/B");
  release.set_value();

  QStringList seen;
  EXPECT_TRUE(
    WaitFor(
      [&]() {
        const QStringList shown = Shown(dialog);
        seen.append(shown);
        return shown == QStringList{"/b"};
      }));
  EXPECT_FALSE(seen.contains("/a"));
}

int main(int argc, char ** argv)
{
  // Widgets need a QApplication.  The test runs headless; see the ENV set on
  // this test in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
