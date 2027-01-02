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
#include <QApplication>
#include <QDialog>
#include <QLineEdit>
#include <QList>
#include <QListWidget>
#include <QListWidgetItem>
#include <QMetaObject>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QWidget>

#include <functional>
#include <initializer_list>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <mapviz/select_frame_dialog.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

namespace
{
using Frames = std::vector<std::string>;

void AddFrames(tf2_ros::Buffer & buffer, std::initializer_list<const char *> frames)
{
  for (const char * frame : frames) {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.child_frame_id = frame;
    transform.transform.rotation.w = 1.0;
    buffer.setTransform(transform, "test", true);
  }
}

/// A buffer with the frames map, and @p frames in it.
std::shared_ptr<tf2_ros::Buffer> MakeBuffer(std::initializer_list<const char *> frames)
{
  auto buffer = std::make_shared<tf2_ros::Buffer>(
    std::make_shared<rclcpp::Clock>(RCL_ROS_TIME));
  AddFrames(*buffer, frames);
  return buffer;
}

QStringList Shown(const QDialog & dialog)
{
  QStringList shown;
  const auto * list = dialog.findChild<QListWidget *>();
  for (int row = 0; row < list->count(); row++) {
    shown.append(list->item(row)->text());
  }
  return shown;
}

/// Calls @p show, which opens a dialog that runs its own event loop, and uses
/// @p answer on that dialog.
template<typename Show>
auto Answer(std::function<void(QDialog &)> answer, Show show)
{
  QTimer timer;
  QObject::connect(
    &timer, &QTimer::timeout, &timer, [&timer, answer = std::move(answer)]() {
      if (auto * dialog = qobject_cast<QDialog *>(QApplication::activeModalWidget())) {
        timer.stop();
        answer(*dialog);
      }
    });
  timer.start(5);
  return show();
}
}  // namespace

TEST(SelectFrameDialog, ListsTheFramesThatMatchTheFilter)
{
  const auto buffer = MakeBuffer({"robot", "Radar", "camera"});
  mapviz::SelectFrameDialog dialog(buffer);
  EXPECT_EQ(QStringList({"Radar", "camera", "map", "robot"}), Shown(dialog));

  auto * filter = dialog.findChild<QLineEdit *>();
  filter->setText("RA");
  EXPECT_EQ(QStringList({"Radar", "camera"}), Shown(dialog));
  // What is returned is from the filtered list.
  dialog.findChild<QListWidget *>()->setCurrentRow(1);
  EXPECT_EQ("camera", dialog.selectedFrame());

  filter->setText("nothing");
  EXPECT_EQ(QStringList(), Shown(dialog));
  EXPECT_EQ("", dialog.selectedFrame());

  filter->clear();
  EXPECT_EQ(QStringList({"Radar", "camera", "map", "robot"}), Shown(dialog));
}

TEST(SelectFrameDialog, KeepsTheSelectionWhenFramesAppear)
{
  const auto buffer = MakeBuffer({"robot"});
  mapviz::SelectFrameDialog dialog(buffer);
  dialog.findChild<QListWidget *>()->setCurrentRow(1);
  ASSERT_EQ("robot", dialog.selectedFrame());

  // One before it and one after it.  The dialog looks for more every second.
  AddFrames(*buffer, {"camera", "wheel"});
  ASSERT_TRUE(QMetaObject::invokeMethod(&dialog, "fetchFrames"));
  EXPECT_EQ(QStringList({"camera", "map", "robot", "wheel"}), Shown(dialog));
  EXPECT_EQ("robot", dialog.selectedFrame());
}

TEST(SelectFrameDialog, ReturnsTheSelectedFrameOnlyWhenAccepted)
{
  const auto buffer = MakeBuffer({"camera", "robot"});
  const auto show = [&buffer]() {return mapviz::SelectFrameDialog::selectFrame(buffer);};
  const auto select = [](QDialog & dialog) {
      dialog.findChild<QListWidget *>()->setCurrentRow(2);
    };
  EXPECT_EQ("robot", Answer([&](QDialog & dialog) {select(dialog); dialog.accept();}, show));
  EXPECT_EQ("", Answer([&](QDialog & dialog) {select(dialog); dialog.reject();}, show));
}

TEST(SelectFrameDialog, ReturnsEverySelectedFrame)
{
  const auto buffer = MakeBuffer({"camera", "robot"});
  const auto show = [&buffer]() {return mapviz::SelectFrameDialog::selectFrames(buffer);};
  const auto select = [](QDialog & dialog) {
      auto * list = dialog.findChild<QListWidget *>();
      list->clearSelection();
      list->item(0)->setSelected(true);
      list->item(2)->setSelected(true);
    };
  EXPECT_EQ(
    Frames({"camera", "robot"}),
    Answer([&](QDialog & dialog) {select(dialog); dialog.accept();}, show));
  EXPECT_EQ(Frames(), Answer([&](QDialog & dialog) {select(dialog); dialog.reject();}, show));
}

TEST(SelectFrameDialog, IsEmptyWithoutABuffer)
{
  mapviz::SelectFrameDialog dialog(nullptr);
  EXPECT_EQ(QStringList(), Shown(dialog));
  EXPECT_EQ("", dialog.selectedFrame());
  EXPECT_EQ(Frames(), dialog.selectedFrames());
}

int main(int argc, char ** argv)
{
  // Widgets need a QApplication.  The test runs headless; see the ENV set on
  // this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
