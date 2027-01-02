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
#include <QAbstractButton>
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
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QEnterEvent>
#include <QEvent>
#include <QFile>
#include <QIODevice>
#include <QImage>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QMenu>
#include <QMessageBox>
#include <QMetaObject>
#include <QObject>
#include <QPointF>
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
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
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
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "swri_transform_util/local_xy_util.h"
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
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
  using Mapviz::TogglePinConfigPanel;
  using Mapviz::UpdateFrames;
  using Mapviz::canvas_;
  using Mapviz::capture_directory_;
  using Mapviz::image_transport_menu_;
  using Mapviz::lat_lon_pos_label_;
  using Mapviz::node_;
  using Mapviz::record_timer_;
  using Mapviz::rec_button_;
  using Mapviz::recenter_button_;
  using Mapviz::save_timer_;
  using Mapviz::screenshot_button_;
  using Mapviz::stop_button_;
  using Mapviz::tf_manager_;
  using Mapviz::ui_;
  using Mapviz::vid_writer_;
  using Mapviz::xy_pos_label_;

  /// Adds a frame to TF.
  void AddFrame(const std::string & parent, const std::string & child)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = parent;
    transform.child_frame_id = child;
    transform.transform.rotation.w = 1.0;
    tf_buf_->setTransform(transform, "test", true);
  }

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

QStringList Items(const QComboBox * list)
{
  QStringList items;
  for (int i = 0; i < list->count(); i++) {
    items.append(list->itemText(i));
  }
  return items;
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

TEST_F(MainWindowTest, ListsTheFramesAsTheyArrive)
{
  MainWindow window;
  window.Initialize();
  window.AddFrame("odom", "base_link");
  window.UpdateFrames();
  EXPECT_EQ(QStringList({"base_link", "odom"}), Items(window.ui_.fixedframe));
  EXPECT_EQ(QStringList({"<none>", "base_link", "odom"}), Items(window.ui_.targetframe));
  // Nothing was chosen, so mapviz chooses the fixed frame, but the view follows
  // nothing.
  EXPECT_EQ("odom", window.ui_.fixedframe->currentText());
  EXPECT_EQ("<none>", window.ui_.targetframe->currentText());

  window.AddFrame("map", "odom");
  window.UpdateFrames();
  EXPECT_EQ(QStringList({"base_link", "map", "odom"}), Items(window.ui_.fixedframe));
  EXPECT_EQ("map", window.ui_.fixedframe->currentText());
}

TEST_F(MainWindowTest, KeepsTheChosenFramesWhenOthersArrive)
{
  MainWindow window;
  window.Initialize();
  window.AddFrame("map", "odom");
  window.AddFrame("odom", "base_link");
  window.UpdateFrames();
  window.ui_.fixedframe->setCurrentText("odom");
  window.ui_.targetframe->setCurrentText("base_link");

  window.AddFrame("base_link", "a_sensor");
  window.UpdateFrames();
  EXPECT_EQ(
    QStringList({"a_sensor", "base_link", "map", "odom"}), Items(window.ui_.fixedframe));
  EXPECT_EQ("odom", window.ui_.fixedframe->currentText());
  EXPECT_EQ("base_link", window.ui_.targetframe->currentText());
}

TEST_F(MainWindowTest, ListsASavedFrameThatArrivesLater)
{
  MainWindow window;
  window.Initialize();
  window.ui_.fixedframe->setEditText("map");
  window.ui_.targetframe->setEditText("robot");
  window.AddFrame("odom", "base_link");
  window.UpdateFrames();
  // They can be chosen again, even though TF doesn't have them.
  EXPECT_EQ(QStringList({"base_link", "odom", "map"}), Items(window.ui_.fixedframe));
  EXPECT_EQ(
    QStringList({"<none>", "base_link", "odom", "robot"}), Items(window.ui_.targetframe));
  EXPECT_EQ("map", window.ui_.fixedframe->currentText());
  EXPECT_EQ("robot", window.ui_.targetframe->currentText());
}

TEST_F(MainWindowTest, ListsTheFixedFrameAsATargetOnceItArrives)
{
  MainWindow window;
  window.Initialize();
  window.ui_.fixedframe->setEditText("world");
  window.AddFrame("base_link", "camera");
  window.UpdateFrames();
  EXPECT_EQ(QStringList({"<none>", "base_link", "camera"}), Items(window.ui_.targetframe));

  // The fixed frames were the same as before, with the one that was missing, so
  // mapviz took it that nothing had changed.
  window.AddFrame("world", "base_link");
  window.UpdateFrames();
  EXPECT_EQ(QStringList({"base_link", "camera", "world"}), Items(window.ui_.fixedframe));
  EXPECT_EQ(
    QStringList({"<none>", "base_link", "camera", "world"}), Items(window.ui_.targetframe));
}

TEST_F(MainWindowTest, LeavesTheFrameListsAloneWhileNothingChanges)
{
  MainWindow window;
  window.Initialize();
  window.ui_.fixedframe->setEditText("missing");
  window.AddFrame("odom", "base_link");
  window.UpdateFrames();

  // They were filled again every second while TF didn't have the fixed frame,
  // which moved the cursor of someone who was typing one.
  window.ui_.fixedframe->setEditText("mising");
  window.ui_.fixedframe->lineEdit()->setCursorPosition(3);
  window.UpdateFrames();
  EXPECT_EQ("mising", window.ui_.fixedframe->currentText());
  EXPECT_EQ(3, window.ui_.fixedframe->lineEdit()->cursorPosition());
}

TEST_F(MainWindowTest, ShowsWhereTheMouseIs)
{
  MainWindow window;
  window.show();
  ASSERT_TRUE(QTest::qWaitForWindowExposed(&window));
  EXPECT_FALSE(window.xy_pos_label_->isVisible());

  // With as many decimals as a pixel needs.
  Q_EMIT window.canvas_->Hover(1234.5678, -9.8765, 1.0);
  EXPECT_TRUE(window.xy_pos_label_->isVisible());
  EXPECT_EQ("fixed: 1235, -10", window.xy_pos_label_->text());
  Q_EMIT window.canvas_->Hover(1234.5678, -9.8765, 0.05);
  EXPECT_EQ("fixed: 1234.57, -9.88", window.xy_pos_label_->text());
  Q_EMIT window.canvas_->Hover(1234.5678, -9.8765, 20.0);
  EXPECT_EQ("fixed: 1235, -10", window.xy_pos_label_->text());

  window.ui_.fixedframe->setEditText("odom");
  Q_EMIT window.canvas_->Hover(1.0, 2.0, 1.0);
  EXPECT_EQ("odom: 1, 2", window.xy_pos_label_->text());
  // TF can't say where this is on the Earth.
  EXPECT_FALSE(window.lat_lon_pos_label_->isVisible());

  // The mouse left the map.
  Q_EMIT window.canvas_->Hover(0.0, 0.0, 0.0);
  EXPECT_FALSE(window.xy_pos_label_->isVisible());
}

TEST_F(MainWindowTest, ShowsTheLatitudeAndLongitudeOfTheMouse)
{
  const auto talker = std::make_shared<rclcpp::Node>("test_main_window_origin");
  const auto publisher = talker->create_publisher<geometry_msgs::msg::PoseStamped>(
    "/local_xy_origin", rclcpp::QoS(1).transient_local());
  geometry_msgs::msg::PoseStamped origin;
  origin.header.frame_id = "map";
  origin.pose.position.x = -98.5;
  origin.pose.position.y = 29.25;
  origin.pose.orientation.w = 1.0;
  publisher->publish(origin);

  MainWindow window;
  window.show();
  ASSERT_TRUE(QTest::qWaitForWindowExposed(&window));
  window.AddFrame("map", "odom");
  window.UpdateFrames();
  ASSERT_EQ("map", window.ui_.fixedframe->currentText());
  ASSERT_TRUE(
    QTest::qWaitFor([&]() {return window.tf_manager_->LocalXyUtil()->Initialized();}, 10000));

  // A pixel is just less than 0.00001 degrees of latitude, and just more than
  // that of longitude.
  Q_EMIT window.canvas_->Hover(0.0, 0.0, 1.0);
  EXPECT_TRUE(window.lat_lon_pos_label_->isVisible());
  EXPECT_EQ("lat/lon: 29.250000, -98.50000", window.lat_lon_pos_label_->text());

  // About 0.01 degrees to the north and to the east.
  Q_EMIT window.canvas_->Hover(972.7, 1108.5, 100.0);
  EXPECT_EQ("lat/lon: 29.2600, -98.490", window.lat_lon_pos_label_->text());

  // It isn't left over from another frame.
  window.ui_.fixedframe->setEditText("unconnected");
  Q_EMIT window.canvas_->Hover(0.0, 0.0, 1.0);
  EXPECT_TRUE(window.xy_pos_label_->isVisible());
  EXPECT_FALSE(window.lat_lon_pos_label_->isVisible());

  window.ui_.fixedframe->setEditText("map");
  Q_EMIT window.canvas_->Hover(0.0, 0.0, 1.0);
  EXPECT_TRUE(window.lat_lon_pos_label_->isVisible());
  Q_EMIT window.canvas_->Hover(0.0, 0.0, 0.0);
  EXPECT_FALSE(window.lat_lon_pos_label_->isVisible());
}

/// Publishes topics for the Auto button to find.
class AutoSetupTest : public MainWindowTest
{
protected:
  template<typename Message>
  void Advertise(const std::string & topic, const rclcpp::QoS & qos)
  {
    publishers_.push_back(talker_->create_publisher<Message>(topic, qos));
  }

  /// Waits until @p window knows about every publisher.
  ::testing::AssertionResult IsFoundBy(const MainWindow & window) const
  {
    const auto is_found = [&]() {
        for (const auto & publisher : publishers_) {
          const auto expected = std::count_if(
            publishers_.begin(), publishers_.end(), [&](const auto & other) {
              return std::string(other->get_topic_name()) == publisher->get_topic_name();
            });
          if (window.node_->count_publishers(publisher->get_topic_name()) !=
            static_cast<size_t>(expected))
          {
            return false;
          }
        }
        return true;
      };
    return QTest::qWaitFor(is_found, 10000) ?
           ::testing::AssertionSuccess() : ::testing::AssertionFailure() << "not found";
  }

  /// A setting of the display in @p row.
  static std::string Setting(const MainWindow & window, int row, const std::string & name)
  {
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    window.Display(row)->SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return YAML::Load(emitter.c_str())[name].as<std::string>("");
  }

  rclcpp::Node::SharedPtr talker_ = std::make_shared<rclcpp::Node>("test_main_window_talker");
  std::vector<rclcpp::PublisherBase::SharedPtr> publishers_;
};

TEST_F(AutoSetupTest, ShowsWhatIsPublished)
{
  Advertise<nav_msgs::msg::Path>("/test_auto/path", rclcpp::QoS(1).transient_local());
  Advertise<sensor_msgs::msg::PointCloud2>("/test_auto/cloud", rclcpp::QoS(1));
  // One of the two can't be received reliably.
  Advertise<sensor_msgs::msg::PointCloud2>("/test_auto/cloud", rclcpp::QoS(1).best_effort());
  MainWindow window;
  window.Initialize();
  window.AddFrame("map", "odom");
  window.AddFrame("odom", "base_link");
  ASSERT_TRUE(IsFoundBy(window));

  window.ui_.autobutton->click();

  // The map is below everything else, and lines are above point clouds.
  const QStringList displays{
    "map: OpenStreetMap", "/test_auto/cloud: /test_auto/cloud",
    "/test_auto/path: /test_auto/path"};
  ASSERT_EQ(displays, window.Shown());
  EXPECT_EQ("mapviz_plugins/tile_map", window.Display(0)->Type());
  EXPECT_EQ("mapviz_plugins/pointcloud2", window.Display(1)->Type());
  EXPECT_EQ("mapviz_plugins/path", window.Display(2)->Type());
  EXPECT_EQ("map", window.ui_.fixedframe->currentText());
  EXPECT_EQ("base_link", window.ui_.targetframe->currentText());
  EXPECT_EQ(
    "Fixed frame: map.  Target frame: base_link.  Displays added: 3.",
    window.ui_.statusbar->currentMessage());

  const auto reliable = std::to_string(RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  const auto best_effort = std::to_string(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
  const auto transient_local = std::to_string(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  const auto is_volatile = std::to_string(RMW_QOS_POLICY_DURABILITY_VOLATILE);
  EXPECT_EQ(best_effort, Setting(window, 1, "qos_reliability"));
  EXPECT_EQ(is_volatile, Setting(window, 1, "qos_durability"));
  EXPECT_EQ(reliable, Setting(window, 2, "qos_reliability"));
  EXPECT_EQ(transient_local, Setting(window, 2, "qos_durability"));
}

TEST_F(AutoSetupTest, KeepsTheDisplaysThatThereAre)
{
  Advertise<nav_msgs::msg::Path>("/test_auto/shown", rclcpp::QoS(1));
  Advertise<nav_msgs::msg::Path>("/test_auto/new", rclcpp::QoS(1));
  MainWindow window;
  window.Initialize();
  window.Add("mine", NOTE, "my note");
  // This is the same topic, without its slash.
  window.Add("my path", "mapviz_plugins/path", "test_auto/shown");
  window.Add("unfinished", "mapviz_plugins/path", "");
  window.Add("invalid", "mapviz_plugins/path", "not a topic");
  const QStringList before = window.Shown();
  window.ui_.fixedframe->setEditText("my_frame");
  window.AddFrame("map", "base_link");
  ASSERT_TRUE(IsFoundBy(window));

  const auto answer_with = [](QMessageBox::StandardButton button) {
      return [button](QDialog & dialog) {
               auto * box = qobject_cast<QMessageBox *>(&dialog);
               ASSERT_NE(nullptr, box);
               // So that pressing Enter by accident is harmless.
               EXPECT_EQ(box->button(QMessageBox::Cancel), box->defaultButton());
               box->button(button)->click();
             };
    };
  {
    Answer answer(answer_with(QMessageBox::Cancel));
    window.ui_.autobutton->click();
  }
  EXPECT_EQ(before, window.Shown());
  EXPECT_EQ("my_frame", window.ui_.fixedframe->currentText());

  {
    Answer answer(answer_with(QMessageBox::Yes));
    window.ui_.autobutton->click();
  }
  QStringList after = before;
  after.prepend("map: OpenStreetMap");
  after.append("/test_auto/new: /test_auto/new");
  EXPECT_EQ(after, window.Shown());
  EXPECT_EQ("map", window.ui_.fixedframe->currentText());

  // Everything is shown by now.
  {
    Answer answer(answer_with(QMessageBox::Yes));
    window.ui_.autobutton->click();
  }
  EXPECT_EQ(after, window.Shown());
}

TEST_F(AutoSetupTest, SaysThatThereIsNothingToShow)
{
  MainWindow window;
  window.Initialize();
  window.ui_.autobutton->click();

  const auto * box = window.findChild<QMessageBox *>();
  ASSERT_NE(nullptr, box);
  EXPECT_TRUE(box->isVisible());
  EXPECT_EQ("Nothing found", box->windowTitle());
  EXPECT_EQ(QStringList(), window.Shown());
}

TEST_F(AutoSetupTest, AddsTheOthersWhenADisplayFails)
{
  Advertise<nav_msgs::msg::Path>("/test_auto/a_path", rclcpp::QoS(1));
  Advertise<nav_msgs::msg::Path>("/test_auto/unloadable", rclcpp::QoS(1));
  Advertise<nav_msgs::msg::Path>("/test_auto/z_path", rclcpp::QoS(1));
  MainWindow window;
  window.Initialize();
  ASSERT_TRUE(IsFoundBy(window));
  window.ui_.autobutton->click();

  const auto * box = window.findChild<QMessageBox *>();
  ASSERT_NE(nullptr, box);
  EXPECT_TRUE(box->text().contains("mapviz_plugins/path (/test_auto/unloadable)")) <<
    box->text().toStdString();
  const QStringList shown = window.Shown();
  EXPECT_TRUE(shown.contains("/test_auto/a_path: /test_auto/a_path"));
  EXPECT_TRUE(shown.contains("/test_auto/z_path: /test_auto/z_path"));
  EXPECT_TRUE(window.ui_.statusbar->currentMessage().endsWith("Displays added: 3."));
}

TEST_F(MainWindowTest, HidesAnUnpinnedPanelUntilTheMouseIsOverIt)
{
  MainWindow window;
  window.show();
  ASSERT_TRUE(QTest::qWaitForWindowExposed(&window));
  QDockWidget * panel = window.ui_.configdock;
  const int width = panel->width();
  ASSERT_TRUE(window.ui_.configs->isVisible());

  window.TogglePinConfigPanel(false);
  EXPECT_FALSE(window.ui_.configs->isVisible());
  EXPECT_LT(panel->maximumWidth(), 50);

  QEnterEvent enter(QPointF(1, 1), QPointF(1, 1), QPointF(1, 1));
  QCoreApplication::sendEvent(panel, &enter);
  EXPECT_TRUE(window.ui_.configs->isVisible());
  EXPECT_TRUE(QTest::qWaitFor([&]() {return panel->width() >= width;}, 5000)) << panel->width();

  QEvent leave(QEvent::Leave);
  QCoreApplication::sendEvent(panel, &leave);
  EXPECT_FALSE(window.ui_.configs->isVisible());
  EXPECT_LT(panel->maximumWidth(), 50);

  window.TogglePinConfigPanel(true);
  EXPECT_TRUE(window.ui_.configs->isVisible());
  QCoreApplication::sendEvent(panel, &leave);
  EXPECT_TRUE(window.ui_.configs->isVisible());
}

TEST_F(MainWindowTest, KeepsTheImageTransportThatIsPicked)
{
  MainWindow window;
  window.Initialize();
  const auto checked = [&window]() {
      // Opening the menu updates it.
      Q_EMIT window.image_transport_menu_->aboutToShow();
      QStringList transports;
      for (const QAction * action : window.image_transport_menu_->actions()) {
        if (action->isChecked()) {
          transports.append(action->text());
        }
      }
      return transports;
    };
  EXPECT_EQ(QStringList{"raw"}, checked());

  // Only raw is sure to be installed, so add one.
  auto * action = window.image_transport_menu_->addAction("test_transport");
  action->setCheckable(true);
  action->setActionGroup(window.image_transport_menu_->actions().front()->actionGroup());
  int changes = 0;
  QObject::connect(&window, &mapviz::Mapviz::ImageTransportChanged, [&changes]() {changes++;});
  action->trigger();
  EXPECT_EQ(1, changes);
  EXPECT_EQ(QStringList{"test_transport"}, checked());

  window.Save(Path("saved.mvc").toStdString());
  EXPECT_EQ(
    "test_transport",
    YAML::LoadFile(Path("saved.mvc").toStdString())["image_transport"].as<std::string>(""));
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
  // The Auto button shows whatever is published, so keep away from any robots
  // and other tests.
  qputenv("ROS_DOMAIN_ID", QByteArray::number(1 + QCoreApplication::applicationPid() % 100));
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
