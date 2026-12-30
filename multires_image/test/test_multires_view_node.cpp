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

#include <gtest/gtest.h>
#include <QApplication>
#include <QFile>
#include <QIODevice>
#include <QMessageBox>
#include <QObject>
#include <QString>
#include <QTemporaryDir>
#include <QTimer>
#include <QWidget>

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <multires_image/multires_view_node.hpp>

#include "tile_set_on_disk.hpp"

using multires_image::MultiresViewNode;
using multires_image::test::TileSetOnDisk;

namespace
{
/// Starts ROS with an image_path, as the program does.
void StartRos(const std::string & image_path)
{
  const std::string parameter = "image_path:=" + image_path;
  const std::vector<const char *> args = {"test", "--ros-args", "-p", parameter.c_str()};
  rclcpp::init(static_cast<int>(args.size()), args.data());
}

/// Shows the window without its map.  These tests don't need it, and Qt leaks
/// memory for a widget that uses OpenGL, whether that works here or not.
void Show(MultiresViewNode & window)
{
  window.centralWidget()->hide();
  window.show();
}

/// Runs the event loop until the last window closes, as the program does.  False
/// if that takes more than 10 seconds.
bool EndsByItself()
{
  bool timed_out = false;
  QTimer timer;
  QObject::connect(
    &timer, &QTimer::timeout, &timer, [&timed_out]() {
      timed_out = true;
      QApplication::quit();
    });
  timer.start(10000);
  QApplication::exec();
  return !timed_out;
}
}  // namespace

// SIGINT shuts ROS down, but Qt didn't notice, so Ctrl-C didn't end the program
// (#1321).

TEST(MultiresViewNode, ClosesWhenRosShutsDown)
{
  const TileSetOnDisk on_disk(256, 256);
  StartRos(on_disk.GeoFile());
  MultiresViewNode window;
  Show(window);
  ASSERT_TRUE(window.isVisible());
  EXPECT_EQ(nullptr, window.findChild<QMessageBox *>());

  rclcpp::shutdown();
  EXPECT_TRUE(EndsByItself());
  EXPECT_FALSE(window.isVisible());
}

TEST(MultiresViewNode, ClosesWhileItSaysThatTheTilesFailedToLoad)
{
  // It has no image_path.
  const QTemporaryDir folder;
  const QString path = folder.path() + "/image.geo";
  {
    QFile geo(path);
    ASSERT_TRUE(geo.open(QIODevice::WriteOnly));
    geo.write("image_width: 256\n");
  }
  StartRos(path.toStdString());
  MultiresViewNode window;
  // This used to return only once someone had closed the message.
  Show(window);
  const auto * box = window.findChild<QMessageBox *>();
  ASSERT_NE(nullptr, box);
  EXPECT_TRUE(box->isVisible());

  rclcpp::shutdown();
  EXPECT_TRUE(EndsByItself());
  EXPECT_FALSE(window.isVisible());
}

TEST(MultiresViewNode, StillClosesByHand)
{
  const TileSetOnDisk on_disk(256, 256);
  StartRos(on_disk.GeoFile());
  {
    MultiresViewNode window;
    Show(window);
    QTimer::singleShot(200, &window, &MultiresViewNode::close);
    EXPECT_TRUE(EndsByItself());
    EXPECT_TRUE(rclcpp::ok());
  }
  rclcpp::shutdown();
}

int main(int argc, char ** argv)
{
  // The window needs a QApplication.  The test runs headless; see the ENV set on
  // it in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
