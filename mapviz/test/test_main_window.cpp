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
#include <QAction>
#include <QApplication>
#include <QByteArray>
#include <QCheckBox>
#include <QCloseEvent>
#include <QColor>
#include <QComboBox>
#include <QCoreApplication>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QIODevice>
#include <QImage>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QMessageBox>
#include <QMetaObject>
#include <QObject>
#include <QPushButton>
#include <QSpinBox>
#include <QStatusBar>
#include <QString>
#include <QStringAlgorithms>
#include <QStringList>
#include <QTemporaryDir>
#include <QTest>
#include <QTimer>
#include <QWidget>
#include <Qt>
#include <QtGlobal>

#include <cstddef>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include <mapviz/color_button.hpp>
#include <mapviz/config_item.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/mapviz.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/video_writer.hpp>
#include <mapviz/widgets.hpp>
#include <mapviz_interfaces/srv/add_mapviz_display.hpp>
#include <mapviz_interfaces/srv/remove_mapviz_display.hpp>
#include <marti_common_msgs/msg/key_value.hpp>
#include <rclcpp/rclcpp.hpp>
#include "ui_mapviz.h"  // NOLINT(build/include_subdir)

namespace
{
// The displays in test_displays.cpp.
constexpr char NOTE[] = "mapviz_test_displays/note";
constexpr char LABEL[] = "mapviz_test_displays/label";
constexpr char BROKEN[] = "mapviz_test_displays/broken";

class MainWindow : public mapviz::Mapviz
{
public:
  MainWindow()
  : Mapviz(true, 0, nullptr) {}

  using Mapviz::AddDisplay;
  using Mapviz::Open;
  using Mapviz::RemoveDisplays;
  using Mapviz::Save;
  using Mapviz::canvas_;
  using Mapviz::capture_directory_;
  using Mapviz::record_timer_;
  using Mapviz::rec_button_;
  using Mapviz::recenter_button_;
  using Mapviz::save_timer_;
  using Mapviz::screenshot_button_;
  using Mapviz::stop_button_;
  using Mapviz::ui_;
  using Mapviz::vid_writer_;

  /// Adds a display with @p text in its form, and selects it.
  void Add(const std::string & name, const std::string & type, const QString & text)
  {
    CreateNewDisplay(name, type, true, false);
    ui_.configs->setCurrentRow(ui_.configs->count() - 1);
    TextOf(ui_.configs->count() - 1)->setText(text);
  }

  mapviz::ConfigItem * Item(int row) const
  {
    return dynamic_cast<mapviz::ConfigItem *>(
      ui_.configs->itemWidget(ui_.configs->item(row)));
  }

  mapviz::MapvizPluginPtr Display(int row) const {return plugins_.at(ui_.configs->item(row));}

  /// The box in a display's form.
  QLineEdit * TextOf(int row) const {return Item(row)->findChild<QLineEdit *>("text");}

  /// The displays in the order they are listed in, each as its name and text.
  QStringList Shown() const
  {
    QStringList shown;
    int drawn = -1;
    for (int row = 0; row < ui_.configs->count(); row++) {
      shown.append(Item(row)->Name() + ": " + TextOf(row)->text());
      // The list, the displays and the order they are drawn in have to agree.
      EXPECT_EQ(Item(row)->Name().toStdString(), Display(row)->Name());
      EXPECT_LT(drawn, Display(row)->DrawOrder());
      drawn = Display(row)->DrawOrder();
    }
    EXPECT_EQ(static_cast<size_t>(ui_.configs->count()), plugins_.size());
    return shown;
  }

  bool Recording() const {return vid_writer_->isRecording();}
};

/// Answers the next dialog that opens.  Those run their own event loop, so the
/// answer comes from a timer.
class Answer
{
public:
  explicit Answer(std::function<void(QDialog &)> answer)
  {
    QObject::connect(
      &timer_, &QTimer::timeout, &timer_, [this, answer = std::move(answer)]() {
        auto * dialog = qobject_cast<QDialog *>(QApplication::activeModalWidget());
        if (dialog == nullptr) {
          return;
        }
        if (!asked_) {
          asked_ = true;
          answer(*dialog);
        } else if (++waited_ > 400) {
          ADD_FAILURE() << "The dialog stayed open";
          dialog->reject();
        }
      });
    timer_.start(5);
  }

  ~Answer() {EXPECT_TRUE(asked_) << "No dialog opened";}

private:
  QTimer timer_;
  bool asked_ = false;
  int waited_ = 0;
};

/// Types @p text into a dialog that asks for a name.
void EnterName(QDialog & dialog, const QString & text)
{
  dialog.findChild<QLineEdit *>()->setText(text);
  dialog.accept();
}

/// Picks a display in the dialog that lists them.
void PickDisplay(QDialog & dialog, const QString & type)
{
  auto * list = dialog.findChild<QListWidget *>("displaylist");
  const auto found = list->findItems(type, Qt::MatchExactly);
  ASSERT_EQ(1, found.size());
  list->setCurrentItem(found.front());
  dialog.accept();
}

/// Picks a file or directory in a file dialog.
void PickFile(QDialog & dialog, const QString & path)
{
  // Not selectFile(), which does nothing once the field for the name has the
  // keyboard focus: that can be before or after this.
  dialog.findChild<QLineEdit *>("fileNameEdit")->setText(path);
  // Its accept(), which checks the file, is protected.
  QMetaObject::invokeMethod(&dialog, "accept");
}

QByteArray Read(const QString & path)
{
  QFile file(path);
  return file.open(QIODevice::ReadOnly) ? file.readAll() : QByteArray();
}

void Write(const QString & path, const QByteArray & text)
{
  QFile file(path);
  ASSERT_TRUE(file.open(QIODevice::WriteOnly));
  file.write(text);
}

/// Each test gets an empty home directory, where mapviz keeps its config.
class MainWindowTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_TRUE(home_.isValid());
    qputenv("HOME", home_.path().toLocal8Bit());
    qunsetenv("ROS_WORKSPACE");
  }

  QString Path(const QString & name) const {return home_.filePath(name);}

  /// The files in the home directory with a given extension.
  QStringList Files(const QString & extension) const
  {
    return QDir(home_.path()).entryList({"*" + extension}, QDir::Files);
  }

  QTemporaryDir home_;
};
}  // namespace

TEST_F(MainWindowTest, BringsEverythingBackFromASavedConfig)
{
  MainWindow saved;
  saved.Initialize();
  saved.Add("one", NOTE, "first");
  saved.Add("two", LABEL, "second");
  saved.Add("three", NOTE, "third");

  // Change everything that is saved from what a new window has.
  saved.RenamePlugin(nullptr, "not a display");
  saved.Item(1)->SetName("renamed: \"two\"");
  saved.ui_.configs->SetDrawOrder(saved.ui_.configs->item(2), 1);
  Q_EMIT saved.ui_.configs->ItemsMoved();
  saved.Item(1)->ToggleDraw(false);
  saved.Item(2)->Hide();
  const QStringList displays{"three: third", "one: first", "renamed: \"two\": second"};
  ASSERT_EQ(displays, saved.Shown());

  saved.ui_.fixedframe->setEditText("odom");
  saved.ui_.targetframe->setEditText("robot");
  saved.ui_.actionFix_Orientation->setChecked(true);
  saved.ui_.actionRotate_90->setChecked(true);
  saved.ui_.actionEnable_Antialiasing->setChecked(false);
  saved.ui_.actionShow_Capture_Tools->setChecked(false);
  saved.ui_.actionShow_Status_Bar->setChecked(false);
  saved.ui_.actionConfig_Dock->setChecked(false);
  saved.ui_.uselatesttransforms->setChecked(false);
  saved.ui_.min_view_scale->setValue(0.25);
  saved.ui_.max_view_scale->setValue(64.0);
  saved.ui_.lean_25d->setValue(30);
  saved.SelectBackgroundColor(QColor("#123456"));
  saved.canvas_->SetViewScale(2.5f);
  saved.canvas_->SetOffsetX(12.5f);
  saved.canvas_->SetOffsetY(-7.25f);
  saved.capture_directory_ = Path("captures").toStdString();
  saved.Save(Path("saved.mvc").toStdString());

  MainWindow opened;
  opened.Initialize();
  opened.Add("old", NOTE, "goes away");
  opened.Open(Path("saved.mvc").toStdString());

  EXPECT_EQ(displays, opened.Shown());
  EXPECT_EQ(NOTE, opened.Display(0)->Type());
  EXPECT_EQ(LABEL, opened.Display(2)->Type());
  EXPECT_TRUE(opened.Display(0)->Visible());
  EXPECT_FALSE(opened.Display(1)->Visible());
  EXPECT_FALSE(opened.Item(0)->Collapsed());
  EXPECT_TRUE(opened.Item(2)->Collapsed());

  EXPECT_EQ("odom", opened.ui_.fixedframe->currentText());
  EXPECT_EQ("robot", opened.ui_.targetframe->currentText());
  EXPECT_TRUE(opened.ui_.actionFix_Orientation->isChecked());
  EXPECT_TRUE(opened.ui_.actionRotate_90->isChecked());
  EXPECT_FALSE(opened.ui_.actionEnable_Antialiasing->isChecked());
  EXPECT_FALSE(opened.ui_.actionShow_Capture_Tools->isChecked());
  EXPECT_FALSE(opened.ui_.actionShow_Status_Bar->isChecked());
  EXPECT_FALSE(opened.ui_.actionConfig_Dock->isChecked());
  EXPECT_FALSE(opened.ui_.uselatesttransforms->isChecked());
  EXPECT_FLOAT_EQ(0.25f, opened.canvas_->MinViewScale());
  EXPECT_FLOAT_EQ(64.0f, opened.canvas_->MaxViewScale());
  EXPECT_FLOAT_EQ(2.5f, opened.canvas_->ViewScale());
  EXPECT_FLOAT_EQ(12.5f, opened.canvas_->OffsetX());
  EXPECT_FLOAT_EQ(-7.25f, opened.canvas_->OffsetY());
  EXPECT_DOUBLE_EQ(0.3, opened.canvas_->Lean());
  EXPECT_EQ(QColor("#123456"), opened.ui_.bg_color->color());
  EXPECT_EQ(saved.capture_directory_, opened.capture_directory_);
  EXPECT_TRUE(opened.windowTitle().startsWith("saved.mvc ("));

  // That includes any setting that isn't checked above.
  opened.Save(Path("again.mvc").toStdString());
  EXPECT_FALSE(Read(Path("saved.mvc")).isEmpty());
  EXPECT_EQ(
    Read(Path("saved.mvc")).toStdString(), Read(Path("again.mvc")).toStdString());
}

TEST_F(MainWindowTest, AddsTheDisplayThatIsPicked)
{
  MainWindow window;
  window.Initialize();
  {
    Answer answer([](QDialog & dialog) {PickDisplay(dialog, "label");});
    window.ui_.addbutton->click();
  }
  ASSERT_EQ(QStringList{"new display: "}, window.Shown());
  EXPECT_EQ(LABEL, window.Display(0)->Type());

  {
    Answer answer([](QDialog & dialog) {dialog.reject();});
    window.ui_.addbutton->click();
  }
  EXPECT_EQ(1, window.ui_.configs->count());
}

TEST_F(MainWindowTest, SaysThatADisplayCannotBeCreated)
{
  MainWindow window;
  window.Initialize();
  QString message;
  const auto read_warning = [&message](QDialog & dialog) {
      message = dynamic_cast<QMessageBox &>(dialog).text();
      dialog.accept();
    };
  std::unique_ptr<Answer> warning;
  {
    Answer answer([&](QDialog & dialog) {
        PickDisplay(dialog, "broken");
        warning = std::make_unique<Answer>(read_warning);
      });
    window.ui_.addbutton->click();
  }
  warning.reset();
  EXPECT_TRUE(message.contains(BROKEN)) << message.toStdString();
  EXPECT_EQ(QStringList(), window.Shown());
}

TEST_F(MainWindowTest, DuplicatesTheSelectedDisplay)
{
  MainWindow window;
  window.Initialize();
  // Nothing is selected.
  window.ui_.duplicatebutton->click();
  EXPECT_EQ(QStringList(), window.Shown());

  window.Add("one", LABEL, "first");
  window.Add("two", NOTE, "second");
  window.ui_.configs->setCurrentRow(0);
  window.Item(0)->ToggleDraw(false);
  window.ui_.duplicatebutton->click();
  ASSERT_EQ(QStringList({"one: first", "two: second", "one: first"}), window.Shown());
  EXPECT_EQ(LABEL, window.Display(2)->Type());
  EXPECT_FALSE(window.Display(2)->Visible());

  // The copy has settings of its own.
  window.TextOf(2)->setText("changed");
  EXPECT_EQ(QStringList({"one: first", "two: second", "one: changed"}), window.Shown());
}

TEST_F(MainWindowTest, RenamesTheSelectedDisplay)
{
  MainWindow window;
  window.Initialize();
  // Nothing is selected, so this asks for nothing.
  window.ui_.renamebutton->click();

  window.Add("one", NOTE, "first");
  window.Add("two", NOTE, "second");
  window.ui_.configs->setCurrentRow(0);
  {
    Answer answer([](QDialog & dialog) {
        EXPECT_EQ("one", dialog.findChild<QLineEdit *>()->text());
        EnterName(dialog, "renamed");
      });
    window.ui_.renamebutton->click();
  }
  const QStringList renamed{"renamed: first", "two: second"};
  EXPECT_EQ(renamed, window.Shown());

  // It keeps its name when the dialog is canceled, or nothing is entered.
  {
    Answer answer([](QDialog & dialog) {
        dialog.findChild<QLineEdit *>()->setText("canceled");
        dialog.reject();
      });
    window.ui_.renamebutton->click();
  }
  {
    Answer answer([](QDialog & dialog) {EnterName(dialog, "");});
    window.ui_.renamebutton->click();
  }
  EXPECT_EQ(renamed, window.Shown());
}

TEST_F(MainWindowTest, RemovesTheSelectedDisplay)
{
  MainWindow window;
  window.Initialize();
  // Nothing is selected.
  window.ui_.removebutton->click();

  window.Add("one", NOTE, "first");
  window.Add("two", NOTE, "second");
  window.Add("three", NOTE, "third");
  window.ui_.configs->setCurrentRow(1);
  const std::weak_ptr<mapviz::MapvizPlugin> removed = window.Display(1);
  window.ui_.removebutton->click();
  // The canvas must not draw it either.
  EXPECT_TRUE(removed.expired());

  // Another one added gets a place of its own.
  window.Add("four", NOTE, "fourth");
  EXPECT_EQ(
    QStringList({"one: first", "three: third", "four: fourth"}), window.Shown());

  window.ui_.actionClear->trigger();
  EXPECT_EQ(QStringList(), window.Shown());
}

TEST_F(MainWindowTest, HasKeyboardShortcutsForTheSelectedDisplay)
{
  MainWindow window;
  window.show();
  const auto press = [&window](Qt::Key key) {
      // Without a window manager, it isn't activated again after a dialog.
      window.activateWindow();
      ASSERT_TRUE(QTest::qWaitForWindowActive(&window));
      window.canvas_->setFocus();
      QTest::keyClick(window.canvas_, key, Qt::ControlModifier);
    };
  {
    Answer answer([](QDialog & dialog) {PickDisplay(dialog, "note");});
    press(Qt::Key_N);
  }
  ASSERT_EQ(QStringList{"new display: "}, window.Shown());
  window.ui_.configs->setCurrentRow(0);

  {
    Answer answer([](QDialog & dialog) {EnterName(dialog, "renamed");});
    press(Qt::Key_R);
  }
  EXPECT_EQ(QStringList{"renamed: "}, window.Shown());

  press(Qt::Key_D);
  EXPECT_EQ(QStringList({"renamed: ", "renamed: "}), window.Shown());

  press(Qt::Key_X);
  EXPECT_EQ(QStringList{"renamed: "}, window.Shown());
}

TEST_F(MainWindowTest, AddsAndRemovesDisplaysForOtherNodes)
{
  MainWindow window;
  window.Initialize();
  window.Add("one", NOTE, "first");

  using mapviz_interfaces::srv::AddMapvizDisplay;
  const auto request = std::make_shared<AddMapvizDisplay::Request>();
  const auto response = std::make_shared<AddMapvizDisplay::Response>();
  request->name = "two";
  request->type = NOTE;
  request->visible = true;
  request->draw_order = 1;
  request->properties.resize(1);
  request->properties[0].key = "text";
  request->properties[0].value = "second";
  window.AddDisplay(request, response);
  EXPECT_TRUE(response->success) << response->message;
  EXPECT_EQ(QStringList({"two: second", "one: first"}), window.Shown());

  // The same name and type change that display.
  request->visible = false;
  request->draw_order = -1;
  request->properties[0].value = "changed";
  window.AddDisplay(request, response);
  EXPECT_TRUE(response->success) << response->message;
  EXPECT_EQ(QStringList({"one: first", "two: changed"}), window.Shown());
  EXPECT_FALSE(window.Display(1)->Visible());

  request->name = "three";
  request->type = BROKEN;
  window.AddDisplay(request, response);
  EXPECT_FALSE(response->success);
  EXPECT_EQ(2, window.ui_.configs->count());

  using mapviz_interfaces::srv::RemoveMapvizDisplay;
  const auto remove = std::make_shared<RemoveMapvizDisplay::Request>();
  const auto removed = std::make_shared<RemoveMapvizDisplay::Response>();
  remove->name = "one";
  window.RemoveDisplays(remove, removed);
  EXPECT_TRUE(removed->success) << removed->message;
  EXPECT_EQ(QStringList{"two: changed"}, window.Shown());
  window.RemoveDisplays(remove, removed);
  EXPECT_FALSE(removed->success);
}

TEST_F(MainWindowTest, SavesAndOpensTheFileThatIsPicked)
{
  MainWindow window;
  window.Initialize();
  window.Add("one", NOTE, "first");
  {
    // The extension is added.
    Answer answer([this](QDialog & dialog) {PickFile(dialog, Path("picked"));});
    window.ui_.actionSave_config->trigger();
  }
  // Opening a file that isn't there would show another dialog.
  ASSERT_TRUE(QFile::exists(Path("picked.mvc")));
  EXPECT_TRUE(window.windowTitle().startsWith("picked.mvc ("));

  window.Add("two", NOTE, "second");
  {
    Answer answer([](QDialog & dialog) {dialog.reject();});
    window.ui_.actionOpen_config->trigger();
  }
  EXPECT_EQ(QStringList({"one: first", "two: second"}), window.Shown());
  {
    Answer answer([this](QDialog & dialog) {PickFile(dialog, Path("picked.mvc"));});
    window.ui_.actionOpen_config->trigger();
  }
  EXPECT_EQ(QStringList{"one: first"}, window.Shown());
}

TEST_F(MainWindowTest, KeepsTheConfigFileWhenADisplayCannotBeSaved)
{
  MainWindow window;
  window.Initialize();
  Write(Path("kept.mvc"), "kept");
  window.Add("one", NOTE, "unsavable");
  window.Save(Path("kept.mvc").toStdString());
  EXPECT_EQ("kept", Read(Path("kept.mvc")).toStdString());
  // Closing the window saves too.
  window.TextOf(0)->clear();
}

TEST_F(MainWindowTest, KeepsTheDisplaysWhenAConfigCannotBeRead)
{
  MainWindow window;
  window.Initialize();
  window.Add("one", NOTE, "first");
  Write(Path("bad.mvc"), "displays: [");
  window.Open(Path("bad.mvc").toStdString());
  window.Open(Path("missing.mvc").toStdString());
  EXPECT_EQ(QStringList{"one: first"}, window.Shown());
}

TEST_F(MainWindowTest, SavesTheConfigWhileItRunsAndWhenItCloses)
{
  const QString config = Path(".mapviz_config");
  {
    MainWindow window;
    window.Initialize();
    EXPECT_TRUE(window.save_timer_.isActive());
    window.Add("one", NOTE, "first");
    EXPECT_FALSE(QFile::exists(config));
    window.save_timer_.setInterval(1);
    EXPECT_TRUE(QTest::qWaitFor([&config]() {return QFile::exists(config);}));
    window.save_timer_.stop();

    window.TextOf(0)->setText("changed");
    QCloseEvent event;
    QCoreApplication::sendEvent(&window, &event);
  }

  // The next one starts with it.
  MainWindow window;
  window.Initialize();
  EXPECT_EQ(QStringList{"one: changed"}, window.Shown());
}

TEST_F(MainWindowTest, DoesNotSaveAConfigItNeverLoaded)
{
  Write(Path(".mapviz_config"), "fixed_frame: kept");
  {
    MainWindow window;
    QCloseEvent event;
    QCoreApplication::sendEvent(&window, &event);
  }
  EXPECT_EQ("fixed_frame: kept", Read(Path(".mapviz_config")).toStdString());
}

TEST_F(MainWindowTest, SavesInTheRosWorkspaceIfThereIsOne)
{
  ASSERT_TRUE(QDir(home_.path()).mkdir("workspace"));
  qputenv("ROS_WORKSPACE", Path("workspace").toLocal8Bit());
  {
    MainWindow window;
    window.GetNode()->set_parameter({"auto_save_backup", false});
    window.Initialize();
    EXPECT_FALSE(window.save_timer_.isActive());
    window.Add("one", NOTE, "first");
  }
  EXPECT_TRUE(QFile::exists(Path("workspace/.mapviz_config")));
  EXPECT_FALSE(QFile::exists(Path(".mapviz_config")));

  MainWindow window;
  window.Initialize();
  EXPECT_EQ(QStringList{"one: first"}, window.Shown());
}

TEST_F(MainWindowTest, RecordsAVideo)
{
  MainWindow window;
  window.Initialize();
  {
    Answer answer([this](QDialog & dialog) {PickFile(dialog, home_.path());});
    window.ui_.actionSet_Capture_Directory->trigger();
  }
  ASSERT_EQ(home_.path().toStdString(), window.capture_directory_);

  window.rec_button_->click();
  EXPECT_TRUE(window.Recording());
  EXPECT_TRUE(window.record_timer_.isActive());
  EXPECT_TRUE(window.stop_button_->isEnabled());
  // Every frame of a video has the same size.
  EXPECT_EQ(window.canvas_->minimumSize(), window.canvas_->maximumSize());

  // The button pauses it, and then goes on with the same video.
  window.rec_button_->click();
  EXPECT_TRUE(window.Recording());
  EXPECT_FALSE(window.record_timer_.isActive());
  EXPECT_TRUE(window.stop_button_->isEnabled());
  window.rec_button_->click();
  EXPECT_TRUE(window.record_timer_.isActive());

  window.stop_button_->click();
  EXPECT_FALSE(window.Recording());
  EXPECT_FALSE(window.record_timer_.isActive());
  EXPECT_FALSE(window.rec_button_->isChecked());
  EXPECT_FALSE(window.stop_button_->isEnabled());
  EXPECT_NE(window.canvas_->minimumSize(), window.canvas_->maximumSize());
  EXPECT_EQ(1, Files(".avi").size());
}

TEST_F(MainWindowTest, StopsRecordingWhenTheVideoCannotBeWritten)
{
  MainWindow window;
  window.Initialize();
  window.capture_directory_ = Path("missing").toStdString();
  window.rec_button_->click();
  EXPECT_FALSE(window.Recording());
  EXPECT_FALSE(window.record_timer_.isActive());
  EXPECT_FALSE(window.rec_button_->isChecked());
  EXPECT_FALSE(window.stop_button_->isEnabled());
  // The window can change size again.
  EXPECT_NE(window.canvas_->minimumSize(), window.canvas_->maximumSize());

  // It works once there is somewhere to write to.
  window.capture_directory_ = home_.path().toStdString();
  window.rec_button_->click();
  EXPECT_TRUE(window.Recording());
  window.stop_button_->click();
  EXPECT_EQ(1, Files(".avi").size());
}

TEST_F(MainWindowTest, SavesAScreenshot)
{
  MainWindow window;
  window.show();
  window.capture_directory_ = Path("missing").toStdString();
  window.screenshot_button_->click();
  EXPECT_FALSE(window.ui_.statusbar->currentMessage().startsWith("Saved image"));

  // What is in it is checked by tools/render_test.py.  Drawing needs OpenGL,
  // which a computer without a display may not have.
  window.capture_directory_ = "~";
  const QImage drawn = window.canvas_->grabFramebuffer();
  window.screenshot_button_->click();
  const QStringList files = Files(".png");
  EXPECT_EQ(drawn.isNull() ? 0 : 1, files.size());
  EXPECT_EQ(
    !drawn.isNull(), window.ui_.statusbar->currentMessage().startsWith("Saved image"));
  for (const QString & file : files) {
    EXPECT_EQ(drawn.size(), QImage(Path(file)).size());
  }
}

TEST_F(MainWindowTest, RecentersTheMap)
{
  MainWindow window;
  window.Initialize();
  window.canvas_->SetOffsetX(100.0f);
  window.canvas_->SetOffsetY(-50.0f);
  window.canvas_->SetViewScale(8.0f);
  window.recenter_button_->click();
  EXPECT_EQ(0.0f, window.canvas_->OffsetX());
  EXPECT_EQ(0.0f, window.canvas_->OffsetY());
  EXPECT_EQ(1.0f, window.canvas_->ViewScale());
}

TEST_F(MainWindowTest, ClearsTheHistoryOfEveryDisplay)
{
  MainWindow window;
  window.Initialize();
  window.Add("one", NOTE, "first");
  window.Add("two", NOTE, "second");
  window.ui_.actionClear_History->trigger();
  EXPECT_EQ(QStringList({"one: ", "two: "}), window.Shown());
}

int main(int argc, char ** argv)
{
  // Leave the user's config, theme and logs alone.
  QTemporaryDir scratch;
  for (const char * name : {"HOME", "XDG_CONFIG_HOME", "ROS_LOG_DIR"}) {
    qputenv(name, scratch.path().toLocal8Bit());
  }
  // Find the displays in test_displays.cpp; see CMakeLists.txt.
  qputenv("AMENT_PREFIX_PATH", MAPVIZ_TEST_PREFIX ":" + qgetenv("AMENT_PREFIX_PATH"));

  // The system's file dialogs aren't widgets that a test can use.
  QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  // The window needs a QApplication.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
