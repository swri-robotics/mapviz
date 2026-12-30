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
#include <QCheckBox>
#include <QClipboard>
#include <QPlainTextEdit>
#include <QPointF>
#include <QString>

#include <memory>
#include <string>

#include <mapviz/map_canvas.hpp>
#include <mapviz_plugins/coordinate_picker_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
#include "ui_coordinate_picker_config.h"  // NOLINT(build/include_subdir)

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

namespace mapviz_plugins
{
class CoordinatePickerPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Mapviz hands these over through Initialize().
    plugin_.tf_buf_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, plugin_.tf_buf_);
    plugin_.map_canvas_ = &canvas_;
    plugin_.ui_.copyCheckBox->setChecked(true);
  }

  /// Clicks on a point given in the fixed frame, @p frame.  The canvas's view
  /// hasn't been moved, so its coordinates are those of the fixed frame.
  void Click(const std::string & frame, double x, double y)
  {
    plugin_.SetTargetFrame(frame);
    plugin_.PointClicked(QPointF(x, y));
  }

  std::string List() const {return plugin_.ui_.coordTextEdit->toPlainText().toStdString();}

  static std::string Copied() {return QApplication::clipboard()->text().toStdString();}

  mapviz::MapCanvas canvas_;
  CoordinatePickerPlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::CoordinatePickerPluginTest;

TEST_F(CoordinatePickerPluginTest, KeepsTheDigitsOfLargeCoordinates)
{
  // This was shown and copied as "5.432e+05, 3.259e+06" (#1235).
  Click("utm", 543210.75, 3258912.5);
  EXPECT_EQ("543210.750, 3258912.500", Copied());
  EXPECT_EQ("543210.750, 3258912.500 (utm)\n", List());
}

TEST_F(CoordinatePickerPluginTest, ShowsLatitudeAndLongitudeToACentimeter)
{
  Click("wgs84", -98.61781234, 29.44512348);
  EXPECT_EQ("-98.6178123, 29.4451235", Copied());

  // This was "5e-05, -1.25e-05".
  Click("wgs84", 0.00005, -0.0000125);
  EXPECT_EQ("0.0000500, -0.0000125", Copied());
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_coordinate_picker_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
