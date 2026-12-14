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
#include <QCoreApplication>
#include <QEvent>
#include <QInputDialog>
#include <QLabel>
#include <QListWidgetItem>
#include <QMessageBox>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QTimer>
#include <QWidget>

#include <string>
#include <utility>
#include <vector>

#include <mapviz/config_item.hpp>
#include <mapviz/display_loader.hpp>
#include <mapviz/config_widget_holder.hpp>

namespace
{
using Renames = std::vector<std::pair<QListWidgetItem *, QString>>;

void Record(mapviz::ConfigItem & config_item, Renames & renames)
{
  QObject::connect(
    &config_item, &mapviz::ConfigItem::NameChanged,
    [&renames](QListWidgetItem * item, const QString & name) {
      renames.emplace_back(item, name);
    });
}
}  // namespace

TEST(ConfigItem, ReportsANewName)
{
  QListWidgetItem item;
  mapviz::ConfigItem config_item;
  config_item.SetListItem(&item);
  Renames renames;
  Record(config_item, renames);

  config_item.SetName("first");
  config_item.SetName("first");
  config_item.SetName("second");

  ASSERT_EQ(2u, renames.size());
  EXPECT_EQ(&item, renames[0].first);
  EXPECT_EQ("first", renames[0].second);
  EXPECT_EQ(&item, renames[1].first);
  EXPECT_EQ("second", renames[1].second);
}

TEST(ConfigItem, ReportsARenameFromTheDialog)
{
  // Mapviz renames the display's plugin when it hears this, so the
  // add_mapviz_display service finds it under its new name (#1013).
  QListWidgetItem item;
  mapviz::ConfigItem config_item;
  config_item.SetListItem(&item);
  config_item.SetName("before");
  Renames renames;
  Record(config_item, renames);

  // Answer the dialog EditName() opens once its event loop is running.
  bool answered = false;
  QTimer::singleShot(
    0, [&answered]() {
      for (QWidget * widget : QApplication::topLevelWidgets()) {
        auto * dialog = qobject_cast<QInputDialog *>(widget);
        if (dialog != nullptr && dialog->isVisible()) {
          dialog->setTextValue("after");
          dialog->accept();
          answered = true;
        }
      }
    });
  config_item.EditName();

  ASSERT_TRUE(answered);
  EXPECT_EQ("after", config_item.Name());
  ASSERT_EQ(1u, renames.size());
  EXPECT_EQ(&item, renames[0].first);
  EXPECT_EQ("after", renames[0].second);
}

TEST(ConfigWidgetHolder, DeletesAWidgetNothingTook)
{
  // A plugin destroyed before Mapviz parented its config widget leaked it.
  QPointer<QWidget> widget;
  QPointer<QLabel> label;
  {
    mapviz::ConfigWidgetHolder holder(new QWidget());
    widget = holder.get();
    label = new QLabel("child", holder);
  }
  EXPECT_TRUE(widget.isNull());
  EXPECT_TRUE(label.isNull());
}

TEST(ConfigWidgetHolder, LeavesAWidgetThePanelTook)
{
  QWidget panel;
  QPointer<QWidget> widget;
  {
    mapviz::ConfigWidgetHolder holder(new QWidget());
    widget = holder.get();
    holder->setParent(&panel);
  }
  ASSERT_FALSE(widget.isNull());
  EXPECT_EQ(&panel, widget->parentWidget());
}

TEST(ConfigWidgetHolder, ForgetsAWidgetItsPanelDeleted)
{
  mapviz::ConfigWidgetHolder holder(new QWidget());
  {
    QWidget panel;
    holder->setParent(&panel);
  }
  // Destroying the holder now must not touch the deleted widget.
  EXPECT_EQ(nullptr, holder.get());
}

TEST(LoadFailures, ShowsThemWithoutBlocking)
{
  // QMessageBox::warning() ran an event loop of its own until the dialog was
  // closed.  A config loads at startup, so SIGINT couldn't end Mapviz while
  // the dialog was up.  Returning at all shows this one doesn't.
  QWidget window;
  QPointer<QMessageBox> box = mapviz::ShowLoadFailures(
    &window, {"mapviz_plugins/grid (Grid) could not be created", "odometry (Odometry) failed"});

  ASSERT_FALSE(box.isNull());
  EXPECT_TRUE(box->isVisible());
  EXPECT_TRUE(box->text().contains("(Grid) could not be created"));
  EXPECT_TRUE(box->text().contains("(Odometry) failed"));

  // It deletes itself once closed.
  box->close();
  QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
  EXPECT_TRUE(box.isNull());
}

int main(int argc, char ** argv)
{
  // Widgets need a QApplication.  The test runs headless; see the ENV set on
  // it in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
