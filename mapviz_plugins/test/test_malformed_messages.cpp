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
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QImage>
#include <QLabel>
#include <QOpenGLWidget>
#include <QRect>
#include <QSize>
#include <QSpinBox>
#include <QString>
#include <Qt>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstring>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <map_msgs/msg/occupancy_grid_update.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <stereo_msgs/msg/disparity_image.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2_ros/buffer.hpp>
#include <mapviz_plugins/disparity_plugin.hpp>
#include <mapviz_plugins/image_overlay.hpp>
#include <mapviz_plugins/image_plugin.hpp>
#include <mapviz_plugins/image_size.hpp>
#include <mapviz_plugins/laserscan_plugin.hpp>
#include <mapviz_plugins/occupancy_grid_plugin.hpp>
#include <mapviz_plugins/path_plugin.hpp>
#include <mapviz_plugins/pointcloud2_plugin.hpp>
#include <mapviz_plugins/robot_image_plugin.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "ui_image_config.h"  // NOLINT(build/include_subdir)
#include "ui_laserscan_config.h"  // NOLINT(build/include_subdir)
#include "ui_occupancy_grid_config.h"  // NOLINT(build/include_subdir)
#include "ui_path_config.h"  // NOLINT(build/include_subdir)
#include "ui_pointcloud2_config.h"  // NOLINT(build/include_subdir)

using map_msgs::msg::OccupancyGridUpdate;
using nav_msgs::msg::OccupancyGrid;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;
using stereo_msgs::msg::DisparityImage;

namespace
{
rclcpp::Node::SharedPtr g_node;

size_t g_logged_lines = 0;

/// An rcutils log output handler that only counts what it is given.
void CountLog(
  const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
  const char *, va_list *)
{
  g_logged_lines++;
}

OccupancyGrid::ConstSharedPtr Grid(uint32_t width, uint32_t height, size_t data_size)
{
  auto grid = std::make_shared<OccupancyGrid>();
  grid->header.frame_id = "map";
  grid->info.width = width;
  grid->info.height = height;
  grid->info.resolution = 1.0;
  grid->data.resize(data_size, 0);
  return grid;
}

OccupancyGrid::ConstSharedPtr Grid(uint32_t width, uint32_t height)
{
  return Grid(width, height, static_cast<size_t>(width) * height);
}

OccupancyGridUpdate::ConstSharedPtr Update(
  int32_t x, int32_t y, uint32_t width, uint32_t height, size_t data_size)
{
  auto update = std::make_shared<OccupancyGridUpdate>();
  update->x = x;
  update->y = y;
  update->width = width;
  update->height = height;
  update->data.resize(data_size, 100);
  return update;
}

OccupancyGridUpdate::ConstSharedPtr Update(int32_t x, int32_t y, uint32_t width, uint32_t height)
{
  return Update(x, y, width, height, static_cast<size_t>(width) * height);
}

PointField Field(const std::string & name, uint32_t offset)
{
  PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = PointField::FLOAT32;
  field.count = 1;
  return field;
}

/// A cloud of @p count points, each x, y, z and intensity as floats.
std::shared_ptr<PointCloud2> Cloud(size_t count)
{
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->height = 1;
  cloud->width = static_cast<uint32_t>(count);
  cloud->fields = {Field("x", 0), Field("y", 4), Field("z", 8), Field("intensity", 12)};
  cloud->point_step = 16;
  cloud->row_step = cloud->point_step * cloud->width;
  cloud->data.resize(cloud->row_step);
  for (size_t i = 0; i < count; i++) {
    const float values[] = {
      static_cast<float>(i), 2.0f * static_cast<float>(i), 3.0f, 0.5f};
    std::memcpy(&cloud->data[i * cloud->point_step], values, sizeof(values));
  }
  return cloud;
}

/// A cloud of one point with a FLOAT32 field for each of @p names, holding
/// the matching entry of @p values, or zero.
std::shared_ptr<PointCloud2> CloudWithFields(
  const std::vector<std::string> & names, const std::vector<float> & values = {})
{
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->height = 1;
  cloud->width = 1;
  for (size_t i = 0; i < names.size(); i++) {
    cloud->fields.push_back(Field(names[i], static_cast<uint32_t>(4 * i)));
  }
  cloud->point_step = static_cast<uint32_t>(4 * names.size());
  cloud->row_step = cloud->point_step;
  cloud->data.resize(cloud->row_step);
  for (size_t i = 0; i < values.size() && i < names.size(); i++) {
    std::memcpy(&cloud->data[4 * i], &values[i], sizeof(float));
  }
  return cloud;
}
}  // namespace

namespace mapviz_plugins
{
class OccupancyGridPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Receiving a grid looks up its transform, which Mapviz normally makes
    // possible through Initialize().  That also needs an OpenGL context, so
    // hand over a transform manager directly.
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
  }

  void Receive(const OccupancyGrid::ConstSharedPtr & grid) {plugin_.handleGrid(grid);}
  void Receive(const OccupancyGridUpdate::ConstSharedPtr & update)
  {
    plugin_.handleGridUpdate(update);
  }

  /// Works out the grid's position, as is done before each frame drawn.
  void Transform() {plugin_.Transform();}
  bool IsDrawn() const {return plugin_.grid_ && plugin_.transformed_;}
  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  /// Subscribes to another topic, as editing it in the config widget does.
  void ChangeTopic(const std::string & topic) {plugin_.connectCallback(topic, plugin_.qos_);}

  bool HasGrid() const {return static_cast<bool>(plugin_.grid_);}

  /// The size of the shown grid's texture.
  size_t TextureWidth() const {return plugin_.texture_width_;}
  size_t TextureHeight() const {return plugin_.texture_height_;}

  /// Bytes the grid's texture buffers take.
  size_t BufferBytes() const
  {
    return plugin_.raw_buffer_.size() + plugin_.color_buffer_.size();
  }

  /// Stands in for a GPU that takes textures up to @p size cells across.
  void SetMaxTextureSize(size_t size) {plugin_.max_texture_size_ = size;}

  /// The value of a cell as it will be drawn.
  int Cell(size_t col, size_t row) const
  {
    return plugin_.raw_buffer_[col + row * plugin_.texture_width_];
  }

  OccupancyGridPlugin plugin_;
};

class PointCloud2PluginTest : public ::testing::Test
{
protected:
  static PointCloud2Plugin::Scan Decode(const PointCloud2::ConstSharedPtr & cloud)
  {
    return PointCloud2Plugin::DecodeScan(cloud);
  }

  /// handleScan() drops a scan without features.
  static bool Dropped(const PointCloud2Plugin::Scan & scan) {return scan.new_features.empty();}

  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Receiving a cloud looks up its transform and repaints, which Mapviz
    // normally makes possible through Initialize().  That also needs an
    // OpenGL context, so hand over a transform manager and canvas directly.
    plugin_.tf_buf_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, plugin_.tf_buf_);
    plugin_.canvas_ = &canvas_;
  }

  /// Puts the origin of "odom" at (@p x, 0) in "map", at @p time, or always if
  /// it is 0.
  void MoveOdom(double x, const rclcpp::Time & time = rclcpp::Time())
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "map";
    transform.header.stamp = time;
    transform.child_frame_id = "odom";
    transform.transform.translation.x = x;
    transform.transform.rotation.w = 1.0;
    plugin_.tf_buf_->setTransform(transform, "test", time.nanoseconds() == 0);
  }

  /// Works out positions that are missing, as is done before each frame drawn.
  void Transform() {plugin_.Transform();}

  /// The x and y of each point drawn for the first buffered cloud.  Empty if
  /// the cloud isn't drawn.
  std::vector<float> DrawnPoints() const
  {
    const PointCloud2Plugin::Scan & scan = plugin_.scans_.at(0);
    return scan.transformed && !scan.gl_color.empty() ? scan.gl_point : std::vector<float>();
  }

  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  /// Delivers @p cloud the way the subscription does.
  void Receive(const PointCloud2::ConstSharedPtr & cloud)
  {
    plugin_.handleScan(std::make_shared<PointCloud2Plugin::Scan>(Decode(cloud)));
  }

  /// Subscribes to another topic, as picking one in the config widget does.
  void ChangeTopic(const std::string & topic) {plugin_.connectCallback(topic, plugin_.qos_);}

  void LoadConfig(const std::string & yaml) {plugin_.LoadConfigPlugin(YAML::Load(yaml), "");}

  /// The choices in the Color Transformer list, in order.
  std::vector<std::string> Transformers() const
  {
    std::vector<std::string> transformers;
    for (int i = 0; i < plugin_.ui_.color_transformer->count(); i++) {
      transformers.push_back(plugin_.ui_.color_transformer->itemText(i).toStdString());
    }
    return transformers;
  }

  void SelectTransformer(const std::string & transformer)
  {
    const int index = plugin_.ui_.color_transformer->findText(QString::fromStdString(transformer));
    ASSERT_GE(index, 0) << transformer << " is not in the list";
    plugin_.ui_.color_transformer->setCurrentIndex(index);
  }

  std::string SelectedTransformer() const
  {
    return plugin_.ui_.color_transformer->currentText().toStdString();
  }

  /// The transformer the display's config would be saved with.
  std::string SavedTransformer()
  {
    YAML::Emitter emitter;
    emitter << YAML::BeginMap;
    plugin_.SaveConfigPlugin(emitter, "");
    emitter << YAML::EndMap;
    return YAML::Load(emitter.c_str())["color_transformer"].as<std::string>();
  }

  size_t BufferedScans() const {return plugin_.scans_.size();}

  /// The minimum and maximum value that points are colored between.
  std::pair<double, double> AutoRange() const {return {plugin_.min_value_, plugin_.max_value_};}

  /// The color of the first point of the @p index th buffered scan.
  QColor ScanColor(size_t index) const
  {
    const std::vector<uint8_t> & color = plugin_.scans_.at(index).gl_color;
    if (color.size() < 3) {
      return QColor();
    }
    return QColor(color[0], color[1], color[2]);
  }

  QOpenGLWidget canvas_;
  PointCloud2Plugin plugin_;
};

class DisparityPluginTest : public ::testing::Test
{
protected:
  /// A one row disparity image with @p values, for disparities from @p min
  /// to @p max.
  static DisparityImage::ConstSharedPtr Disparity(
    float min, float max, const std::vector<float> & values)
  {
    auto disparity = std::make_shared<DisparityImage>();
    disparity->min_disparity = min;
    disparity->max_disparity = max;
    disparity->image.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
    disparity->image.height = 1;
    disparity->image.width = static_cast<uint32_t>(values.size());
    disparity->image.step = static_cast<uint32_t>(values.size() * sizeof(float));
    disparity->image.data.resize(disparity->image.step);
    // memcpy() from an empty vector's null data() is undefined, even for
    // zero bytes.
    if (!values.empty()) {
      std::memcpy(disparity->image.data.data(), values.data(), disparity->image.step);
    }
    return disparity;
  }

  void Receive(const DisparityImage::ConstSharedPtr & disparity)
  {
    plugin_.handleDisparity(disparity);
  }

  bool HasImage() const {return plugin_.has_image_;}

  /// The color pixel @p col of the image is drawn with.
  cv::Vec3b Color(int col) const {return plugin_.disparity_color_(0, col);}

  /// The size the image is scaled to on a 60 by 40 canvas with @p config.
  cv::Size ScaledSize(const std::string & config)
  {
    QOpenGLWidget canvas;
    canvas.resize(60, 40);
    plugin_.SetNode(*g_node);
    plugin_.canvas_ = &canvas;
    plugin_.LoadConfigPlugin(YAML::Load(config), "");
    const cv::Size2d size = plugin_.DrawnSize();
    plugin_.ScaleImage(size.width, size.height);
    plugin_.canvas_ = nullptr;
    return plugin_.scaled_image_.size();
  }

  DisparityPlugin plugin_;
};

class LaserScanPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Receiving a scan looks up its transform, which Mapviz normally makes
    // possible through Initialize().  That also needs an OpenGL context, so
    // hand over a transform manager directly.
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, std::make_shared<tf2_ros::Buffer>(g_node->get_clock()));
  }

  void Receive(const LaserScan::ConstSharedPtr & scan) {plugin_.handleLaserScan(scan);}

  void UseLatestTransforms() {plugin_.SetUseLatestTransforms(true);}
  bool UsesLatestTransforms() const {return plugin_.use_latest_transforms_;}

  /// Works out positions that are missing, as is done before each frame drawn.
  void Transform() {plugin_.Transform();}
  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  size_t KeptScans() const {return plugin_.scans_.size();}
  QSpinBox * BufferSize() {return plugin_.ui_.bufferSize;}

  /// The ranges of the points kept from the last scan.
  std::vector<float> KeptRanges() const
  {
    std::vector<float> ranges;
    for (const auto & point : plugin_.scans_.back().points) {
      ranges.push_back(point.range);
    }
    return ranges;
  }

  LaserScanPlugin plugin_;
};

class PathPluginTest : public ::testing::Test
{
protected:
  void SetUp() override {plugin_.SetNode(*g_node);}

  /// A path in @p frame_id of @p count poses, a meter apart.
  static nav_msgs::msg::Path::ConstSharedPtr Path(const std::string & frame_id, size_t count)
  {
    auto path = std::make_shared<nav_msgs::msg::Path>();
    path->header.frame_id = frame_id;
    path->poses.resize(count);
    for (size_t i = 0; i < count; i++) {
      path->poses[i].pose.position.x = static_cast<double>(i);
    }
    return path;
  }

  void Receive(const nav_msgs::msg::Path::ConstSharedPtr & path) {plugin_.handlePath(path);}

  /// The frame IDs of the points kept from the last path.
  std::vector<std::string> KeptFrames() const
  {
    std::vector<std::string> frames;
    for (const auto & point : plugin_.points()) {
      frames.push_back(point.source_frame);
    }
    return frames;
  }

  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  PathPlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::DisparityPluginTest;
using mapviz_plugins::LaserScanPluginTest;
using mapviz_plugins::OccupancyGridPluginTest;
using mapviz_plugins::PathPluginTest;
using mapviz_plugins::PointCloud2PluginTest;

TEST_F(OccupancyGridPluginTest, StopsDrawingWithoutATransform)
{
  // It kept drawing the grid where it last was (#1243).
  plugin_.SetTargetFrame("map");
  Receive(Grid(4, 3));
  Transform();
  EXPECT_TRUE(IsDrawn());
  EXPECT_EQ("Map received", Status());

  plugin_.SetTargetFrame("nowhere");
  Transform();
  EXPECT_FALSE(IsDrawn());
  EXPECT_EQ("No transform between map and nowhere", Status());
  Receive(Update(0, 0, 1, 1));
  EXPECT_EQ("No transform between map and nowhere", Status());
  Receive(Grid(4, 3));
  EXPECT_EQ("No transform between map and nowhere", Status());

  plugin_.SetTargetFrame("map");
  Transform();
  EXPECT_TRUE(IsDrawn());
  EXPECT_EQ("OK", Status());
}

TEST_F(OccupancyGridPluginTest, KeepsShowingAnErrorAboutAnUpdate)
{
  plugin_.SetTargetFrame("map");
  Receive(Grid(4, 3));
  Receive(Update(0, 0, 1, 1));
  EXPECT_EQ("Update Received", Status());
  Receive(Update(4, 0, 1, 1));
  EXPECT_EQ("Update is outside of the grid", Status());
  Transform();
  EXPECT_EQ("Update is outside of the grid", Status());
}

TEST_F(OccupancyGridPluginTest, SaysWhenItIgnoresAnUpdateWithoutAGrid)
{
  // It said "Update Received", and kept that after its topic changed (#1243).
  Receive(Update(0, 0, 1, 1));
  EXPECT_EQ("Ignored an update, because no grid has been received", Status());
  ChangeTopic("/display_status_test/grid");
  EXPECT_EQ("No messages received", Status());
}

TEST_F(OccupancyGridPluginTest, DrawsAGrid)
{
  auto grid = std::make_shared<OccupancyGrid>(*Grid(4, 3));
  grid->data[1 + 2 * 4] = 100;
  Receive(grid);

  ASSERT_TRUE(HasGrid());
  EXPECT_EQ(100, Cell(1, 2));
  EXPECT_EQ(0, Cell(2, 1));
}

TEST_F(OccupancyGridPluginTest, DrawsAGridWithANegativeStamp)
{
  auto grid = std::make_shared<OccupancyGrid>(*Grid(4, 3));
  grid->header.stamp.sec = -1;
  EXPECT_NO_THROW(Receive(grid));

  EXPECT_TRUE(HasGrid());
}

TEST_F(OccupancyGridPluginTest, RejectsAGridWithTooLittleData)
{
  // Reading the missing cells runs off the end of the message's data.
  Receive(Grid(4000, 4000, 0));

  EXPECT_FALSE(HasGrid());
}

TEST_F(OccupancyGridPluginTest, KeepsTheLastGoodGridWhenAGridIsRejected)
{
  Receive(Grid(4, 4));
  Receive(Grid(4000, 4000, 0));

  ASSERT_TRUE(HasGrid());
  EXPECT_EQ(0, Cell(3, 3));
}

TEST_F(OccupancyGridPluginTest, RejectsAGridTooBigForTheGpu)
{
  // A side over 16384 cells needs a 32768 cell texture, whose color buffer
  // size wrapped to 0 in 32 bits and was then written past (#1028).
  Receive(Grid(20000, 1));
  EXPECT_FALSE(HasGrid());
}

TEST_F(OccupancyGridPluginTest, KeepsTheLastGoodGridWhenAGridIsTooBig)
{
  SetMaxTextureSize(64);
  Receive(Grid(4, 4));
  Receive(Grid(65, 1));
  ASSERT_TRUE(HasGrid());
  EXPECT_EQ(4u, TextureWidth());

  // As large as the GPU takes is fine.
  Receive(Grid(64, 1));
  EXPECT_EQ(64u, TextureWidth());
}

TEST_F(OccupancyGridPluginTest, FitsTheTextureToEachSideOfTheGrid)
{
  // The texture was square, so this 16 KiB grid took 16384 by 16384 cells of
  // buffers, 1.25 GiB.
  Receive(Grid(16384, 1));
  ASSERT_TRUE(HasGrid());
  EXPECT_EQ(16384u, TextureWidth());
  EXPECT_EQ(2u, TextureHeight());
  EXPECT_LE(BufferBytes(), 16384u * 2u * 5u);

  Receive(Grid(3, 100));
  EXPECT_EQ(4u, TextureWidth());
  EXPECT_EQ(128u, TextureHeight());
}

TEST_F(OccupancyGridPluginTest, ClearsCellsTheLastGridLeft)
{
  auto wide = std::make_shared<OccupancyGrid>(*Grid(8, 2));
  wide->data.assign(wide->data.size(), 100);
  Receive(wide);
  Receive(Grid(3, 3));
  ASSERT_EQ(4u, TextureWidth());
  ASSERT_EQ(4u, TextureHeight());

  // Every cell of the texture outside the new grid is empty, not left from
  // the wide one.
  for (size_t row = 0; row < TextureHeight(); ++row) {
    for (size_t col = 0; col < TextureWidth(); ++col) {
      if (row >= 3 || col >= 3) {
        EXPECT_EQ(0, Cell(col, row)) << col << ", " << row;
      }
    }
  }
}

TEST_F(OccupancyGridPluginTest, AppliesAnUpdate)
{
  Receive(Grid(4, 4));
  Receive(Update(1, 1, 2, 2));

  EXPECT_EQ(0, Cell(0, 0));
  EXPECT_EQ(100, Cell(1, 1));
  EXPECT_EQ(100, Cell(2, 2));
  EXPECT_EQ(0, Cell(3, 3));
}

TEST_F(OccupancyGridPluginTest, IgnoresAnUpdateBeforeAnyGrid)
{
  EXPECT_NO_THROW(Receive(Update(0, 0, 2, 2)));
  EXPECT_FALSE(HasGrid());
}

TEST_F(OccupancyGridPluginTest, RejectsAnUpdateThatRunsOffTheGrid)
{
  Receive(Grid(4, 4));

  // Columns past the edge of the grid used to wrap onto the next row.
  Receive(Update(2, 0, 4, 1));

  EXPECT_EQ(0, Cell(2, 0));
  EXPECT_EQ(0, Cell(0, 1));
  EXPECT_EQ(0, Cell(1, 1));
}

TEST_F(OccupancyGridPluginTest, RejectsAnUpdateOutsideTheGrid)
{
  Receive(Grid(4, 4));

  // Both used to write far outside the texture.
  Receive(Update(1000000, 0, 1, 1));
  Receive(Update(-1, -1, 1, 1));

  EXPECT_EQ(0, Cell(0, 0));
}

TEST_F(OccupancyGridPluginTest, RejectsAnUpdateWithTooLittleData)
{
  Receive(Grid(4, 4));

  // Reading the missing cells runs off the end of the update's data.
  Receive(Update(0, 0, 4, 4, 0));

  EXPECT_EQ(0, Cell(0, 0));
}

using Fields = std::vector<std::string>;

TEST_F(PointCloud2PluginTest, ListsTheTransformersForACloudsFields)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));

  EXPECT_EQ(Fields({"Flat Color", "intensity", "ring", "x", "y", "z"}), Transformers());
}

TEST_F(PointCloud2PluginTest, ReplacesTheTransformersWhenTheTopicChanges)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));
  ChangeTopic("/test_pointcloud2_fields/fewer_fields");
  Receive(CloudWithFields({"x", "y", "z"}));

  EXPECT_EQ(Fields({"Flat Color", "x", "y", "z"}), Transformers());
}

TEST_F(PointCloud2PluginTest, ReplacesTheTransformersWhenTheFieldsChange)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));
  Receive(CloudWithFields({"x", "y", "z"}));
  EXPECT_EQ(Fields({"Flat Color", "x", "y", "z"}), Transformers());

  Receive(CloudWithFields({"x", "y", "z", "intensity"}));
  EXPECT_EQ(Fields({"Flat Color", "intensity", "x", "y", "z"}), Transformers());
}

TEST_F(PointCloud2PluginTest, KeepsTheSelectedFieldWhenTheFieldsChange)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity"}));
  SelectTransformer("y");

  // Adding "ring" moves "y" further down the list.
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));
  EXPECT_EQ("y", SelectedTransformer());
}

TEST_F(PointCloud2PluginTest, FallsBackToFlatColorWhenTheSelectedFieldGoesAway)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity"}));
  SelectTransformer("intensity");

  Receive(CloudWithFields({"x", "y", "z"}));
  EXPECT_EQ("Flat Color", SelectedTransformer());
}

TEST_F(PointCloud2PluginTest, SavedTransformerWaitsForACloudWithItsField)
{
  LoadConfig("color_transformer: ring\n");

  Receive(CloudWithFields({"x", "y", "z"}));
  EXPECT_EQ("Flat Color", SelectedTransformer());

  Receive(CloudWithFields({"x", "y", "z", "ring"}));
  EXPECT_EQ("ring", SelectedTransformer());
}

TEST_F(PointCloud2PluginTest, AppliesALoadedTransformerToADisplayShowingClouds)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));
  SelectTransformer("intensity");

  LoadConfig("color_transformer: ring\n");
  EXPECT_EQ("ring", SelectedTransformer());

  LoadConfig("color_transformer: Flat Color\n");
  EXPECT_EQ("Flat Color", SelectedTransformer());

  // Nothing is left waiting to override a later choice.
  SelectTransformer("x");
  EXPECT_EQ("x", SavedTransformer());
}

TEST_F(PointCloud2PluginTest, LoadedTransformerWithANewTopicWaitsForItsField)
{
  Receive(CloudWithFields({"x", "y", "z", "intensity", "ring"}));
  SelectTransformer("intensity");

  LoadConfig(
    "topic: /test_pointcloud2_fields/new_topic\n"
    "color_transformer: ring\n");
  EXPECT_EQ("Flat Color", SelectedTransformer());

  // The field selected before the config was loaded doesn't come back.
  Receive(CloudWithFields({"x", "y", "z", "intensity"}));
  EXPECT_EQ("Flat Color", SelectedTransformer());

  Receive(CloudWithFields({"x", "y", "z", "ring"}));
  EXPECT_EQ("ring", SelectedTransformer());
}

TEST_F(PointCloud2PluginTest, ColorsEachBufferedScanByItsOwnFields)
{
  // Clouds in the map frame need no transform, so they are buffered.
  plugin_.SetTargetFrame("map");
  LoadConfig(
    "buffer_size: 2\n"
    "use_rainbow: false\n"
    "use_automaxmin: false\n"
    "min_color: '#000000'\n"
    "max_color: '#ffffff'\n"
    "value_min: 0\n"
    "value_max: 10\n");

  // "intensity" is the first feature of the first cloud's points, but the
  // second of the next cloud's, after "amplitude".
  Receive(CloudWithFields({"x", "y", "z", "intensity"}, {0, 0, 0, 10}));
  Receive(CloudWithFields({"x", "y", "z", "amplitude", "intensity"}, {0, 0, 0, 10, 10}));
  ASSERT_EQ(2u, BufferedScans());

  SelectTransformer("intensity");
  EXPECT_EQ(QColor(Qt::white), ScanColor(0));
  EXPECT_EQ(QColor(Qt::white), ScanColor(1));

  // The first cloud has no "amplitude", so it gets the flat color.
  SelectTransformer("amplitude");
  EXPECT_EQ(QColor(Qt::black), ScanColor(0));
  EXPECT_EQ(QColor(Qt::white), ScanColor(1));
}

TEST_F(PointCloud2PluginTest, LeavesNonFiniteValuesOutOfTheAutoRange)
{
  // One infinite value gave the rest of the points the same color (#1232).
  plugin_.SetTargetFrame("map");
  LoadConfig(
    "buffer_size: 5\n"
    "use_rainbow: false\n"
    "use_automaxmin: true\n"
    "min_color: '#000000'\n"
    "max_color: '#ffffff'\n");
  const float inf = std::numeric_limits<float>::infinity();
  for (const float z : {-20.0f, 20.0f, inf, -inf, std::nanf("")}) {
    Receive(CloudWithFields({"x", "y", "z"}, {0, 0, z}));
  }
  ASSERT_EQ(5u, BufferedScans());

  SelectTransformer("z");
  EXPECT_EQ(QColor(Qt::black), ScanColor(0));
  EXPECT_EQ(QColor(Qt::white), ScanColor(1));
  // Infinite values get the color of the end they are past.
  EXPECT_EQ(QColor(Qt::white), ScanColor(2));
  EXPECT_EQ(QColor(Qt::black), ScanColor(3));
  EXPECT_EQ(QColor(Qt::black), ScanColor(4));
}

TEST_F(PointCloud2PluginTest, KeepsTheAutoRangeWhenNoValueIsFinite)
{
  plugin_.SetTargetFrame("map");
  LoadConfig("buffer_size: 1\nuse_automaxmin: true\n");
  Receive(CloudWithFields({"x", "y", "z"}, {0, 0, -20}));
  SelectTransformer("z");
  ASSERT_EQ(std::make_pair(-20.0, -20.0), AutoRange());

  Receive(CloudWithFields({"x", "y", "z"}, {0, 0, std::numeric_limits<float>::infinity()}));
  EXPECT_EQ(std::make_pair(-20.0, -20.0), AutoRange());
}

TEST_F(PointCloud2PluginTest, DrawsACloudAfterTheFixedFrameChanges)
{
  // The colors were cleared and not worked out again, so the cloud was hidden
  // until another one arrived (#1219).
  MoveOdom(10.0);
  plugin_.SetTargetFrame("map");
  Receive(Cloud(2));
  EXPECT_EQ((std::vector<float>{0, 0, 1, 2}), DrawnPoints());
  const QColor color = ScanColor(0);

  plugin_.SetTargetFrame("odom");
  Transform();
  EXPECT_EQ((std::vector<float>{-10, 0, -9, 2}), DrawnPoints());
  EXPECT_EQ(color, ScanColor(0));
}

TEST_F(PointCloud2PluginTest, UsesTheLatestTransformForACloudOlderThanTf)
{
  MoveOdom(10.0, g_node->now());
  plugin_.SetTargetFrame("map");
  auto cloud = Cloud(1);
  cloud->header.stamp.sec = 1;
  Receive(cloud);
  ASSERT_FALSE(DrawnPoints().empty());

  // Only when that option is on.
  plugin_.SetTargetFrame("odom");
  Transform();
  EXPECT_TRUE(DrawnPoints().empty());
  EXPECT_EQ("No transform between map and odom", Status());

  plugin_.SetUseLatestTransforms(true);
  Transform();
  EXPECT_EQ((std::vector<float>{-10, 0}), DrawnPoints());
}

TEST_F(PointCloud2PluginTest, PrefersTheTransformAtTheCloudsTime)
{
  // Otherwise the cloud would be placed by where "odom" is now.
  const rclcpp::Time now = g_node->now();
  MoveOdom(10.0, now - rclcpp::Duration::from_seconds(2.0));
  MoveOdom(20.0, now);
  plugin_.SetUseLatestTransforms(true);
  plugin_.SetTargetFrame("map");
  auto cloud = Cloud(1);
  cloud->header.stamp = now - rclcpp::Duration::from_seconds(2.0);
  Receive(cloud);

  plugin_.SetTargetFrame("odom");
  Transform();
  EXPECT_EQ((std::vector<float>{-10, 0}), DrawnPoints());
}

TEST_F(PointCloud2PluginTest, DrawsACloudThatArrivedBeforeItsTransform)
{
  // It was dropped, and a cloud that is only sent once was never drawn (#1219).
  plugin_.SetTargetFrame("odom");
  Receive(Cloud(1));
  ASSERT_EQ(1u, BufferedScans());
  EXPECT_TRUE(DrawnPoints().empty());
  EXPECT_EQ("No transform between map and odom", Status());

  MoveOdom(10.0);
  Transform();
  EXPECT_EQ((std::vector<float>{-10, 0}), DrawnPoints());
}

TEST_F(PointCloud2PluginTest, KeepsTheBufferSizeTheWidgetShows)
{
  // The widget takes 1 to 100 clouds.  A hand-edited 0 shows as 1, its
  // default, so nothing signaled, and the display kept every cloud it was
  // sent instead.
  plugin_.SetTargetFrame("map");
  LoadConfig("buffer_size: 0\n");

  for (int i = 0; i < 3; i++) {
    Receive(Cloud(1));
  }
  EXPECT_EQ(1u, BufferedScans());
}

TEST_F(PointCloud2PluginTest, DecodesACloud)
{
  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(Cloud(3));

  ASSERT_FALSE(Dropped(scan));
  ASSERT_EQ(3u, scan.points.size());
  EXPECT_FLOAT_EQ(2.0f, scan.points[2].point.x());
  EXPECT_FLOAT_EQ(4.0f, scan.points[2].point.y());
  EXPECT_FLOAT_EQ(3.0f, scan.points[2].point.z());
  EXPECT_EQ(4u, scan.new_features.size());
}

TEST_F(PointCloud2PluginTest, DecodesFieldsAtUnalignedOffsets)
{
  // Fields may sit at any offset.  Reading them through pointers to their
  // types was undefined behavior when the offset wasn't aligned for them.
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->height = 1;
  cloud->width = 2;
  cloud->fields = {Field("x", 1), Field("y", 5), Field("z", 9), Field("range", 13)};
  cloud->fields[3].datatype = PointField::FLOAT64;
  cloud->point_step = 21;
  cloud->row_step = cloud->point_step * cloud->width;
  cloud->data.resize(cloud->row_step);
  for (uint32_t i = 0; i < cloud->width; i++) {
    uint8_t * point = &cloud->data[i * cloud->point_step];
    const float xyz[] = {1.5f + static_cast<float>(i), -2.0f, 3.25f};
    const double range = 7.5 + i;
    std::memcpy(point + 1, xyz, sizeof(xyz));
    std::memcpy(point + 13, &range, sizeof(range));
  }

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  ASSERT_FALSE(Dropped(scan));
  ASSERT_EQ(2u, scan.points.size());
  EXPECT_FLOAT_EQ(2.5f, scan.points[1].point.x());
  EXPECT_FLOAT_EQ(-2.0f, scan.points[1].point.y());
  EXPECT_FLOAT_EQ(3.25f, scan.points[1].point.z());
  ASSERT_EQ(4u, scan.points[1].features.size());
  // Features are ordered as new_features, which is keyed by name.
  const auto range = scan.new_features.find("range");
  ASSERT_NE(scan.new_features.end(), range);
  const auto index = std::distance(scan.new_features.begin(), range);
  EXPECT_FLOAT_EQ(8.5f, scan.points[1].features[index]);
}

TEST_F(PointCloud2PluginTest, DecodesCoordinatesOfAnyType)
{
  // The coordinates were always read as FLOAT32 (#1231).
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->height = 1;
  cloud->width = 2;
  cloud->fields = {Field("x", 0), Field("y", 8), Field("z", 16)};
  cloud->fields[0].datatype = PointField::FLOAT64;
  cloud->fields[1].datatype = PointField::FLOAT64;
  cloud->fields[2].datatype = PointField::INT16;
  cloud->point_step = 18;
  cloud->row_step = cloud->point_step * cloud->width;
  cloud->data.resize(cloud->row_step);
  for (uint32_t i = 0; i < cloud->width; i++) {
    uint8_t * point = &cloud->data[i * cloud->point_step];
    // A float can only hold x to the nearest half meter.
    const double xy[] = {4500000.125 + i, -500000.0625};
    const int16_t z = -7;
    std::memcpy(point, xy, sizeof(xy));
    std::memcpy(point + 16, &z, sizeof(z));
  }

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  ASSERT_FALSE(Dropped(scan));
  ASSERT_EQ(2u, scan.points.size());
  EXPECT_EQ(4500001.125, scan.points[1].point.x());
  EXPECT_EQ(-500000.0625, scan.points[1].point.y());
  EXPECT_EQ(-7.0, scan.points[1].point.z());
}

TEST_F(PointCloud2PluginTest, SkipsThePaddingAfterEachRow)
{
  // Padding was read as points, and moved the rows after it (#1231).
  const auto packed = Cloud(6);
  auto cloud = std::make_shared<PointCloud2>(*packed);
  cloud->height = 3;
  cloud->width = 2;
  cloud->row_step = 2 * cloud->point_step + 20;
  cloud->data.assign(cloud->height * cloud->row_step, 0xAB);
  for (size_t row = 0; row < 3; row++) {
    std::memcpy(&cloud->data[row * cloud->row_step], &packed->data[row * 32], 32);
  }

  // The last row's padding may be left out.
  for (const size_t size : {cloud->data.size(), cloud->data.size() - 20}) {
    SCOPED_TRACE(size);
    cloud->data.resize(size);
    const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
    ASSERT_FALSE(Dropped(scan));
    ASSERT_EQ(6u, scan.points.size());
    for (size_t i = 0; i < 6; i++) {
      EXPECT_EQ(static_cast<double>(i), scan.points[i].point.x());
      EXPECT_EQ(2.0 * static_cast<double>(i), scan.points[i].point.y());
      EXPECT_EQ(3.0, scan.points[i].point.z());
    }
  }
}

TEST_F(PointCloud2PluginTest, DecodesRowsWithoutARowStep)
{
  // Some publishers leave row_step at 0.
  auto cloud = Cloud(6);
  cloud->height = 3;
  cloud->width = 2;
  cloud->row_step = 0;

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  ASSERT_FALSE(Dropped(scan));
  ASSERT_EQ(6u, scan.points.size());
  EXPECT_EQ(5.0, scan.points[5].point.x());
}

TEST_F(PointCloud2PluginTest, OnlyDecodesThePointsInTheData)
{
  const uint32_t max = std::numeric_limits<uint32_t>::max();
  auto cloud = Cloud(3);
  cloud->height = max;
  cloud->width = max;
  EXPECT_EQ(3u, Decode(cloud).points.size());

  // The third point is only partly there.
  cloud->width = 2;
  cloud->row_step = 2 * cloud->point_step;
  cloud->data.resize(cloud->data.size() - 1);
  EXPECT_EQ(2u, Decode(cloud).points.size());

  cloud->row_step = max;
  EXPECT_EQ(2u, Decode(cloud).points.size());

  cloud->width = 0;
  cloud->row_step = 0;
  EXPECT_TRUE(Decode(cloud).points.empty());
}

TEST_F(PointCloud2PluginTest, DecodesABigEndianCloud)
{
  // The byte order was ignored (#1231).
  auto cloud = std::make_shared<PointCloud2>();
  cloud->header.frame_id = "map";
  cloud->height = 1;
  cloud->width = 1;
  cloud->is_bigendian = true;
  // Features are ordered by name.
  cloud->fields = {
    Field("x", 0), Field("y", 4), Field("z", 12), Field("a", 14), Field("b", 18), Field("c", 19)};
  cloud->fields[1].datatype = PointField::FLOAT64;
  cloud->fields[2].datatype = PointField::INT16;
  cloud->fields[3].datatype = PointField::UINT32;
  cloud->fields[4].datatype = PointField::UINT8;
  cloud->data = {
    0x3F, 0xC0, 0x00, 0x00,  // 1.5
    0xC0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // -2.5
    0xFF, 0xFE,  // -2
    0x00, 0x01, 0x00, 0x02,  // 65538
    0x07,  // 7
    0x41, 0x20, 0x00, 0x00  // 10.0
  };
  cloud->point_step = static_cast<uint32_t>(cloud->data.size());
  cloud->row_step = cloud->point_step;

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  ASSERT_FALSE(Dropped(scan));
  ASSERT_EQ(1u, scan.points.size());
  EXPECT_EQ(1.5, scan.points[0].point.x());
  EXPECT_EQ(-2.5, scan.points[0].point.y());
  EXPECT_EQ(-2.0, scan.points[0].point.z());
  EXPECT_EQ((std::vector<float>{65538, 7, 10, 1.5, -2.5, -2}), scan.points[0].features);
}

TEST_F(PointCloud2PluginTest, KeepsTheBitsOfAPackedColor)
{
  // An opaque color packed into a float can be a signaling NaN, whose bits
  // change if it is converted to double and back.
  const uint32_t color = 0xFF8A2030;
  auto cloud = Cloud(1);
  cloud->fields[3].name = "rgb";
  std::memcpy(&cloud->data[12], &color, sizeof(color));

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  ASSERT_EQ(1u, scan.points.size());
  uint32_t decoded = 0;
  std::memcpy(&decoded, &scan.points[0].features[0], sizeof(decoded));
  EXPECT_EQ(color, decoded);
}

TEST_F(PointCloud2PluginTest, DropsACloudWithACoordinateOfUnknownType)
{
  auto cloud = Cloud(2);
  cloud->fields[1].datatype = 0;

  EXPECT_TRUE(Dropped(Decode(cloud)));
}

TEST_F(PointCloud2PluginTest, DecodesACloudWithANegativeStamp)
{
  // Decoding runs on the ROS spin thread, where the exception from converting
  // a stamp before the epoch ended mapviz.
  auto cloud = Cloud(3);
  cloud->header.stamp.sec = -2147483647;
  EXPECT_NO_THROW(Decode(cloud));

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  EXPECT_EQ(0, scan.stamp.nanoseconds());
  EXPECT_FALSE(Dropped(scan));
}

TEST_F(PointCloud2PluginTest, IgnoresATrailingPartialPoint)
{
  auto cloud = Cloud(2);
  cloud->data.resize(cloud->data.size() + 5);

  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);

  ASSERT_FALSE(Dropped(scan));
  EXPECT_EQ(2u, scan.points.size());
}

TEST_F(PointCloud2PluginTest, DropsACloudWithoutCoordinates)
{
  auto cloud = Cloud(2);
  cloud->fields.erase(cloud->fields.begin());

  EXPECT_TRUE(Dropped(Decode(cloud)));
}

TEST_F(PointCloud2PluginTest, DropsACloudWithAZeroPointStep)
{
  // Used to divide by zero while counting the points.
  auto cloud = Cloud(2);
  cloud->point_step = 0;

  EXPECT_TRUE(Dropped(Decode(cloud)));
}

TEST_F(PointCloud2PluginTest, DropsACloudWithACoordinatePastThePoint)
{
  // Used to read far past the end of the cloud's data.
  auto cloud = Cloud(2);
  cloud->fields[2].offset = 1000000;

  EXPECT_TRUE(Dropped(Decode(cloud)));
}

TEST_F(PointCloud2PluginTest, DropsACloudWithAFieldThatRunsOffThePoint)
{
  // The last point's intensity used to be read from past the end of the
  // cloud's data.
  auto cloud = Cloud(2);
  cloud->fields[3].offset = 14;

  EXPECT_TRUE(Dropped(Decode(cloud)));
}

TEST_F(PointCloud2PluginTest, WarnsOnceAboutAFieldOfUnknownType)
{
  // Every point of the cloud used to log the warning.
  auto cloud = Cloud(1000);
  cloud->fields[3].datatype = 0;

  g_logged_lines = 0;
  const rcutils_logging_output_handler_t previous = rcutils_logging_get_output_handler();
  rcutils_logging_set_output_handler(CountLog);
  const mapviz_plugins::PointCloud2Plugin::Scan scan = Decode(cloud);
  rcutils_logging_set_output_handler(previous);

  EXPECT_EQ(1u, g_logged_lines);
  ASSERT_EQ(1000u, scan.points.size());
  EXPECT_FLOAT_EQ(999.0f, scan.points[999].point.x());
  ASSERT_EQ(4u, scan.points[999].features.size());
  // Features are in the order of their names, so the intensity is first.
  EXPECT_FLOAT_EQ(0.0f, scan.points[999].features[0]);
}

TEST_F(DisparityPluginTest, RejectsAnEmptyRange)
{
  // Equal limits used to divide by zero when spreading the colors (#1019).
  Receive(Disparity(5.0f, 5.0f, {5.0f, 5.0f}));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, RejectsAnInvertedRange)
{
  Receive(Disparity(10.0f, 5.0f, {5.0f, 10.0f}));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, RejectsANonFiniteRange)
{
  Receive(Disparity(0.0f, std::numeric_limits<float>::infinity(), {1.0f}));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, ColorsInvalidPixelsAtTheEndsOfTheRange)
{
  // Stereo matchers mark invalid pixels with NaN or infinity, which used to be
  // converted straight to an int.
  const float inf = std::numeric_limits<float>::infinity();
  Receive(
    Disparity(
      0.0f, 10.0f,
      {0.0f, 10.0f, std::nanf(""), inf, -inf, 5.0f, -3.0f, 13.0f}));
  ASSERT_TRUE(HasImage());

  const cv::Vec3b low = Color(0);
  const cv::Vec3b high = Color(1);
  EXPECT_NE(low, high);
  EXPECT_EQ(low, Color(2));
  EXPECT_EQ(high, Color(3));
  EXPECT_EQ(low, Color(4));
  EXPECT_NE(low, Color(5));
  EXPECT_NE(high, Color(5));
  // Values outside the range take the color of its nearest end.
  EXPECT_EQ(low, Color(6));
  EXPECT_EQ(high, Color(7));
}

TEST_F(DisparityPluginTest, RejectsAnImageWithTooLittleData)
{
  // cv_bridge throws on an image whose data is shorter than its rows, and the
  // exception used to escape onto the GUI thread.
  auto disparity = std::make_shared<DisparityImage>(*Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  disparity->image.height = 4000;

  EXPECT_NO_THROW(Receive(disparity));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, RejectsAnImageWithTooShortAStep)
{
  auto disparity = std::make_shared<DisparityImage>(*Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  disparity->image.step = 1;

  EXPECT_NO_THROW(Receive(disparity));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, RejectsAnImageWhoseSizeWrapsAround)
{
  // 2 rows of 0x80000004 bytes is 0x100000008 bytes, which wraps around to 8
  // in 32 bits: cv_bridge before 4.1.1 took the 8 bytes of data for enough,
  // and the second row was read 2 GiB past it.  (OpenCV wants the step of a
  // float image to be a multiple of 4.)
  auto disparity = std::make_shared<DisparityImage>(*Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  disparity->image.height = 2;
  disparity->image.step = 0x80000004u;

  EXPECT_NO_THROW(Receive(disparity));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, RejectsAnEmptyImage)
{
  // Scaling an empty disparity image to the display threw from cv::resize().
  Receive(Disparity(0.0f, 10.0f, {}));
  EXPECT_FALSE(HasImage());
}

TEST_F(DisparityPluginTest, ScalesToAtLeastOnePixel)
{
  // Scaling to 0 pixels threw from cv::resize() on every frame, so nothing on
  // the canvas was drawn (#1221).
  Receive(Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  EXPECT_EQ(cv::Size(30, 20), ScaledSize("{units: percent, width: 50, height: 50}"));
  EXPECT_EQ(cv::Size(1, 1), ScaledSize("{units: percent, width: 0, height: 0}"));
  EXPECT_EQ(cv::Size(1, 1), ScaledSize("{units: pixels, width: 0, height: 0}"));
}

TEST_F(DisparityPluginTest, ShowsAGoodImageAfterABadOne)
{
  auto bad = std::make_shared<DisparityImage>(*Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  bad->image.height = 4000;
  Receive(bad);

  Receive(Disparity(0.0f, 10.0f, {1.0f, 2.0f}));
  EXPECT_TRUE(HasImage());
}

TEST_F(LaserScanPluginTest, ReportsAMissingTransform)
{
  // "OK" replaced the error as soon as the scan was drawn (#1243).
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "laser";
  scan->ranges = {1.0f};
  scan->range_max = 10.0f;
  plugin_.SetTargetFrame("map");
  Receive(scan);
  Transform();
  EXPECT_EQ("No transform between laser and map", Status());

  plugin_.SetTargetFrame("laser");
  Transform();
  EXPECT_EQ("OK", Status());
}

TEST_F(LaserScanPluginTest, DropsRangesOutsideTheLimitsAndNaN)
{
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "map";
  scan->angle_min = 0.0f;
  scan->angle_increment = 0.1f;
  scan->range_min = 0.1f;
  scan->range_max = 50.0f;
  const float inf = std::numeric_limits<float>::infinity();
  scan->ranges = {1.0f, std::nanf(""), 2.0f, inf, -inf, 0.05f, 60.0f, 0.1f, 50.0f};
  Receive(scan);

  // NaN ranges used to be kept as points at NaN coordinates (#1020).
  // Infinite ranges are how REP 117 reports no return, and are dropped as
  // out of range.
  EXPECT_EQ((std::vector<float>{1.0f, 2.0f, 0.1f, 50.0f}), KeptRanges());
}

TEST_F(LaserScanPluginTest, KeepsAScanWithANegativeStamp)
{
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "map";
  scan->header.stamp.sec = -1;
  scan->angle_increment = 0.1f;
  scan->range_min = 0.1f;
  scan->range_max = 50.0f;
  scan->ranges = {1.0f, 2.0f};
  EXPECT_NO_THROW(Receive(scan));

  EXPECT_EQ((std::vector<float>{1.0f, 2.0f}), KeptRanges());
}

TEST_F(LaserScanPluginTest, KeepsAScanStampedAtTheLatestTime)
{
  // Looking up the transform at this stamp threw, after the display had
  // turned latest transforms off for the lookup, and left them off.
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "map";
  scan->header.stamp.sec = std::numeric_limits<int32_t>::max();
  scan->header.stamp.nanosec = 999999999;
  scan->angle_increment = 0.1f;
  scan->range_min = 0.1f;
  scan->range_max = 50.0f;
  scan->ranges = {1.0f, 2.0f};
  // As Mapviz sets it by default.
  UseLatestTransforms();
  EXPECT_NO_THROW(Receive(scan));

  EXPECT_EQ((std::vector<float>{1.0f, 2.0f}), KeptRanges());
  EXPECT_TRUE(UsesLatestTransforms());
}

TEST_F(LaserScanPluginTest, DropsInfiniteRangesWhenTheLimitIsInfinite)
{
  // A scan without an upper limit still has no point where there was no
  // return.
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "map";
  scan->angle_increment = 0.1f;
  scan->range_min = 0.0f;
  scan->range_max = std::numeric_limits<float>::infinity();
  scan->ranges = {1.0f, std::numeric_limits<float>::infinity(), 1000.0f};
  Receive(scan);

  EXPECT_EQ((std::vector<float>{1.0f, 1000.0f}), KeptRanges());
}

TEST_F(LaserScanPluginTest, KeepsAsManyScansAsTheBufferSizeShown)
{
  auto scan = std::make_shared<LaserScan>();
  scan->header.frame_id = "map";
  scan->ranges = {1.0f};
  // A new display kept every scan, until its buffer size was edited (#1218).
  ASSERT_EQ(1, BufferSize()->value());
  for (int i = 0; i < 5; i++) {
    Receive(scan);
  }
  EXPECT_EQ(1u, KeptScans());

  BufferSize()->setValue(3);
  for (int i = 0; i < 5; i++) {
    Receive(scan);
  }
  EXPECT_EQ(3u, KeptScans());

  // Zero keeps every scan.
  BufferSize()->setValue(0);
  for (int i = 0; i < 5; i++) {
    Receive(scan);
  }
  EXPECT_EQ(8u, KeptScans());
}

TEST_F(PathPluginTest, KeepsTheFrameIdOfEachPose)
{
  Receive(Path("odom", 3));
  EXPECT_EQ((std::vector<std::string>{"odom", "odom", "odom"}), KeptFrames());
  EXPECT_EQ(std::string::npos, Status().find("characters long")) << Status();
}

TEST_F(PathPluginTest, TrimsAnUnusuallyLongFrameId)
{
  // Each pose kept its own copy of the frame ID, so a path of a few hundred
  // kilobytes with a long frame ID took gigabytes.
  const size_t max = mapviz_plugins::PathPlugin::MAX_FRAME_ID_LENGTH;
  const std::string frame_id = std::string(max, 'f') + std::string(60000, 'x');
  Receive(Path(frame_id, 3));

  const std::vector<std::string> frames = KeptFrames();
  ASSERT_EQ(3u, frames.size());
  for (const auto & frame : frames) {
    EXPECT_EQ(std::string(max, 'f'), frame);
  }
  EXPECT_NE(std::string::npos, Status().find("60256 characters long")) << Status();
}

TEST_F(PathPluginTest, KeepsAFrameIdOfTheMaximumLength)
{
  const std::string frame_id(mapviz_plugins::PathPlugin::MAX_FRAME_ID_LENGTH, 'f');
  Receive(Path(frame_id, 2));
  EXPECT_EQ((std::vector<std::string>{frame_id, frame_id}), KeptFrames());
  EXPECT_EQ(std::string::npos, Status().find("characters long")) << Status();
}

namespace mapviz_plugins
{
class ImageFeeder
{
public:
  static void Receive(ImagePlugin & plugin, const sensor_msgs::msg::Image::ConstSharedPtr & image)
  {
    plugin.handleImage(image);
  }

  /// The size the image is scaled to on a 60 by 40 canvas with @p config.
  static cv::Size ScaledSize(ImagePlugin & plugin, const std::string & config)
  {
    QOpenGLWidget canvas;
    canvas.resize(60, 40);
    plugin.canvas_ = &canvas;
    plugin.LoadConfigPlugin(YAML::Load(config), "");
    const cv::Size2d size = plugin.DrawnSize();
    plugin.ScaleImage(size.width, size.height);
    plugin.canvas_ = nullptr;
    return plugin.scaled_image_.size();
  }

  static void SetCanvas(ImagePlugin & plugin, QOpenGLWidget * canvas) {plugin.canvas_ = canvas;}

  // What the controls do when the user changes them.
  static void ChooseUnits(ImagePlugin & plugin, const QString & units) {plugin.SetUnits(units);}
  static void ChooseRotation(ImagePlugin & plugin, const QString & degrees)
  {
    plugin.SetRotation(degrees);
  }
  static void EnterWidth(ImagePlugin & plugin, double width) {plugin.ui_.width->setValue(width);}
  static void KeepRatio(ImagePlugin & plugin, bool keep)
  {
    plugin.ui_.keep_ratio->setChecked(keep);
  }

  /// The size shown in the controls, which is also the one used.
  static cv::Size2d Size(const ImagePlugin & plugin)
  {
    EXPECT_DOUBLE_EQ(plugin.ui_.width->value(), plugin.width_);
    EXPECT_DOUBLE_EQ(plugin.ui_.height->value(), plugin.height_);
    return {plugin.width_, plugin.height_};
  }

  /// The blue channel of the image that is drawn, before it is scaled.
  static cv::Mat Blue(const ImagePlugin & plugin)
  {
    cv::Mat blue;
    cv::extractChannel(plugin.rotated_image_, blue, 0);
    return blue;
  }
};
}  // namespace mapviz_plugins

/// An Image display that takes images directly and records its errors.
class ReceivingImagePlugin : public mapviz_plugins::ImagePlugin
{
public:
  void handleImage(const sensor_msgs::msg::Image::ConstSharedPtr & image)
  {
    mapviz_plugins::ImageFeeder::Receive(*this, image);
  }

  void PrintError(const std::string & message) override
  {
    errors.push_back(message);
    ImagePlugin::PrintError(message);
  }

  std::vector<std::string> errors;
};

TEST(ImagePlugin, ReportsAnImageOpenCvCannotConvert)
{
  // cv_bridge accepts a YUV 4:2:2 image an odd number of pixels wide, but
  // OpenCV's conversion to BGR throws, and nothing caught that.  OpenCV
  // before 4.10 or so converts it, and then there is no failure to report.
  try {
    cv::Mat converted;
    cv::cvtColor(cv::Mat(2, 3, CV_8UC2, cv::Scalar::all(128)), converted, cv::COLOR_YUV2BGR_UYVY);
    GTEST_SKIP() << "OpenCV " << CV_VERSION << " converts odd width YUV 4:2:2 images";
  } catch (const cv::Exception &) {
  }

  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->encoding = sensor_msgs::image_encodings::YUV422;
  image->width = 3;
  image->height = 2;
  image->step = 6;
  image->data.assign(12, 128);

  EXPECT_NO_THROW(plugin.handleImage(image));
  ASSERT_EQ(1u, plugin.errors.size());
  EXPECT_EQ(0u, plugin.errors[0].rfind("Could not convert the image", 0)) << plugin.errors[0];
}

TEST(ImagePlugin, ReportsAnEncodingWithNoChannelCount)
{
  // image_encodings threw std::runtime_error for these, which cv_bridge didn't
  // turn into its own exception, so it escaped the display.
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  for (const char * encoding : {"64F", "32S", "16U"}) {
    SCOPED_TRACE(encoding);
    plugin.errors.clear();
    auto image = std::make_shared<sensor_msgs::msg::Image>();
    image->encoding = encoding;
    image->width = 2;
    image->height = 2;
    image->step = 16;
    image->data.assign(32, 0);

    EXPECT_NO_THROW(plugin.handleImage(image));
    ASSERT_EQ(1u, plugin.errors.size());
    EXPECT_EQ(0u, plugin.errors[0].rfind("Could not convert the image", 0)) << plugin.errors[0];
  }
}

TEST(ImagePlugin, ScalesToAtLeastOnePixel)
{
  // Scaling to 0 pixels threw from cv::resize() on every frame, so nothing on
  // the canvas was drawn (#1221).
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->encoding = sensor_msgs::image_encodings::BGR8;
  image->width = 100;
  image->height = 10;
  image->step = 300;
  image->data.assign(3000, 128);
  plugin.handleImage(image);

  using mapviz_plugins::ImageFeeder;
  EXPECT_EQ(
    cv::Size(20, 2),
    ImageFeeder::ScaledSize(plugin, "{units: pixels, width: 20, height: 9, keep_ratio: true}"));
  // The height would be 0.2.
  EXPECT_EQ(
    cv::Size(2, 1),
    ImageFeeder::ScaledSize(plugin, "{units: pixels, width: 2, height: 9, keep_ratio: true}"));
  // The size would be 0.6 by 0.4, and rounds to 1 by 0.
  EXPECT_EQ(
    cv::Size(1, 1),
    ImageFeeder::ScaledSize(plugin, "{units: percent, width: 1, height: 1, keep_ratio: false}"));
}

/// An image whose blue values are @p blue, row by row.
sensor_msgs::msg::Image::SharedPtr BlueImage(uint32_t width, const std::vector<uint8_t> & blue)
{
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->encoding = sensor_msgs::image_encodings::BGR8;
  image->width = width;
  image->height = static_cast<uint32_t>(blue.size()) / width;
  image->step = 3 * width;
  for (const uint8_t value : blue) {
    image->data.insert(image->data.end(), {value, 0, 0});
  }
  return image;
}

TEST(ImagePlugin, ConvertsTheSizeOnlyWhenTheUnitsChange)
{
  // Choosing the same units again converted the size again (#1256).
  using mapviz_plugins::ImageFeeder;
  QOpenGLWidget canvas;
  canvas.resize(1000, 500);
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  ImageFeeder::SetCanvas(plugin, &canvas);
  plugin.LoadConfigPlugin(YAML::Load("{width: 325, height: 240, keep_ratio: false}"), "");

  ImageFeeder::ChooseUnits(plugin, "pixels");
  EXPECT_EQ(cv::Size2d(325.0, 240.0), ImageFeeder::Size(plugin));
  ImageFeeder::ChooseUnits(plugin, "percent");
  EXPECT_EQ(cv::Size2d(32.5, 48.0), ImageFeeder::Size(plugin));
  ImageFeeder::ChooseUnits(plugin, "percent");
  EXPECT_EQ(cv::Size2d(32.5, 48.0), ImageFeeder::Size(plugin));
  // The percentage isn't rounded to a whole number first.
  ImageFeeder::ChooseUnits(plugin, "pixels");
  EXPECT_EQ(cv::Size2d(325.0, 240.0), ImageFeeder::Size(plugin));
  ImageFeeder::SetCanvas(plugin, nullptr);
}

TEST(ImagePlugin, RotatesTheImageItShows)
{
  // A new rotation was only used for the next image (#1256).
  using mapviz_plugins::ImageFeeder;
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  // Nothing to rotate yet.
  ImageFeeder::ChooseRotation(plugin, "90");
  ImageFeeder::ChooseRotation(plugin, "0");
  plugin.handleImage(BlueImage(3, {1, 2, 3, 4, 5, 6}));

  struct Rotation
  {
    const char * degrees;
    cv::Size size;
    std::vector<uint8_t> blue;
  };
  const std::vector<Rotation> rotations = {
    {"0", {3, 2}, {1, 2, 3, 4, 5, 6}}, {"180", {3, 2}, {6, 5, 4, 3, 2, 1}},
    {"90", {2, 3}, {4, 1, 5, 2, 6, 3}}, {"270", {2, 3}, {3, 6, 2, 5, 1, 4}},
    {"180", {3, 2}, {6, 5, 4, 3, 2, 1}}, {"0", {3, 2}, {1, 2, 3, 4, 5, 6}}};
  for (const Rotation & rotation : rotations) {
    SCOPED_TRACE(rotation.degrees);
    ImageFeeder::ChooseRotation(plugin, rotation.degrees);
    const cv::Mat shown = ImageFeeder::Blue(plugin);
    EXPECT_EQ(rotation.size, shown.size());
    EXPECT_EQ(
      rotation.blue, std::vector<uint8_t>(shown.begin<uint8_t>(), shown.end<uint8_t>()));
  }

  // The next image is rotated too, and so is the one shown when a config loads.
  ImageFeeder::ChooseRotation(plugin, "90");
  plugin.handleImage(BlueImage(2, {7, 8}));
  EXPECT_EQ(cv::Size(1, 2), ImageFeeder::Blue(plugin).size());
  plugin.LoadConfigPlugin(YAML::Load("rotation: 0"), "");
  EXPECT_EQ(cv::Size(2, 1), ImageFeeder::Blue(plugin).size());
}

TEST(ImagePlugin, ShowsTheHeightThatKeepsTheRatio)
{
  // It was only updated by the next image (#1256).
  using mapviz_plugins::ImageFeeder;
  QOpenGLWidget canvas;
  canvas.resize(1000, 500);
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  ImageFeeder::SetCanvas(plugin, &canvas);
  plugin.LoadConfigPlugin(YAML::Load("{width: 300, height: 170, keep_ratio: true}"), "");
  // There is no ratio to keep without an image.
  ImageFeeder::EnterWidth(plugin, 200);
  EXPECT_EQ(cv::Size2d(200.0, 170.0), ImageFeeder::Size(plugin));

  plugin.handleImage(BlueImage(4, {1, 2, 3, 4, 5, 6, 7, 8}));
  EXPECT_EQ(cv::Size2d(200.0, 100.0), ImageFeeder::Size(plugin));
  ImageFeeder::EnterWidth(plugin, 100);
  EXPECT_EQ(cv::Size2d(100.0, 50.0), ImageFeeder::Size(plugin));
  ImageFeeder::ChooseRotation(plugin, "90");
  EXPECT_EQ(cv::Size2d(100.0, 200.0), ImageFeeder::Size(plugin));
  // The canvas is half as high as it is wide.
  ImageFeeder::ChooseUnits(plugin, "percent");
  EXPECT_EQ(cv::Size2d(10.0, 40.0), ImageFeeder::Size(plugin));
  ImageFeeder::EnterWidth(plugin, 20);
  EXPECT_EQ(cv::Size2d(20.0, 80.0), ImageFeeder::Size(plugin));

  // Loading a config whose height doesn't fit the ratio.
  plugin.LoadConfigPlugin(
    YAML::Load("{units: pixels, width: 60, height: 7, rotation: 0, keep_ratio: true}"), "");
  EXPECT_EQ(cv::Size2d(60.0, 30.0), ImageFeeder::Size(plugin));

  ImageFeeder::KeepRatio(plugin, false);
  ImageFeeder::EnterWidth(plugin, 90);
  EXPECT_EQ(cv::Size2d(90.0, 30.0), ImageFeeder::Size(plugin));
  ImageFeeder::KeepRatio(plugin, true);
  EXPECT_EQ(cv::Size2d(90.0, 45.0), ImageFeeder::Size(plugin));
  ImageFeeder::SetCanvas(plugin, nullptr);
}

TEST(ImagePlugin, RejectsAnEmptyImage)
{
  // An image with no pixels converted to an empty cv::Mat, and scaling that
  // to the display threw from cv::resize() when it was next drawn.
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  for (const auto & [width, height] : {std::pair<uint32_t, uint32_t>{0, 4}, {4, 0}, {0, 0}}) {
    SCOPED_TRACE(std::to_string(width) + " by " + std::to_string(height));
    plugin.errors.clear();
    auto image = std::make_shared<sensor_msgs::msg::Image>();
    image->encoding = sensor_msgs::image_encodings::BGR8;
    image->width = width;
    image->height = height;
    image->step = 3 * width;

    EXPECT_NO_THROW(plugin.handleImage(image));
    ASSERT_EQ(1u, plugin.errors.size());
    EXPECT_EQ("The image is empty", plugin.errors[0]);
  }
}

TEST(ImagePlugin, RejectsAnImageWhoseSizeWrapsAround)
{
  // As for the disparity display: the second row was read 2 GiB past the
  // image's 4 bytes of data.
  ReceivingImagePlugin plugin;
  plugin.SetNode(*g_node);
  auto image = std::make_shared<sensor_msgs::msg::Image>();
  image->encoding = sensor_msgs::image_encodings::BGR8;
  image->width = 1;
  image->height = 2;
  image->step = 0x80000002u;
  image->data.assign(4, 128);

  EXPECT_NO_THROW(plugin.handleImage(image));
  ASSERT_EQ(1u, plugin.errors.size());
  EXPECT_EQ(0u, plugin.errors[0].rfind("Image of 2 rows", 0)) << plugin.errors[0];
}

/// An image of @p width by @p height pixels of @p encoding, with rows of
/// @p step bytes and @p data_bytes bytes of data.
sensor_msgs::msg::Image SizedImage(
  const std::string & encoding, uint32_t width, uint32_t height, uint32_t step,
  size_t data_bytes)
{
  sensor_msgs::msg::Image image;
  image.encoding = encoding;
  image.width = width;
  image.height = height;
  image.step = step;
  image.data.resize(data_bytes);
  return image;
}

TEST(ImageSize, AcceptsAnImageWhoseDataHoldsItsRows)
{
  using sensor_msgs::image_encodings::BGR8;
  using sensor_msgs::image_encodings::TYPE_32FC1;
  EXPECT_EQ("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 4, 2, 12, 24)));
  // Rows may be padded, and the data may run on past the last one.
  EXPECT_EQ("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 4, 2, 16, 40)));
  EXPECT_EQ("", mapviz_plugins::CheckImageSize(SizedImage(TYPE_32FC1, 3, 1, 12, 12)));
  EXPECT_EQ("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 0, 0, 0, 0)));
  // An encoding with no known pixel size is left to cv_bridge.
  EXPECT_EQ("", mapviz_plugins::CheckImageSize(SizedImage("64F", 4, 2, 0, 0)));
}

TEST(ImageSize, RejectsAStepShorterThanARow)
{
  using sensor_msgs::image_encodings::BGR8;
  using sensor_msgs::image_encodings::TYPE_32FC1;
  EXPECT_NE("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 4, 2, 11, 24)));
  // 0x40000000 pixels of 4 bytes is 0x100000000 bytes, which wraps around to
  // 0 in 32 bits, so a step of 4 passed cv_bridge before 4.1.1.
  EXPECT_NE("", mapviz_plugins::CheckImageSize(SizedImage(TYPE_32FC1, 0x40000000u, 1, 4, 4)));
}

TEST(ImageSize, RejectsTooLittleData)
{
  using sensor_msgs::image_encodings::BGR8;
  EXPECT_NE("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 4, 2, 12, 23)));
  EXPECT_NE("", mapviz_plugins::CheckImageSize(SizedImage(BGR8, 1, 2, 0x80000002u, 4)));
}

TEST(RobotImage, ScalesDownAnImageTooLargeForTheGpu)
{
  // OpenGL made no texture from it, so nothing was shown (#1265).
  using mapviz_plugins::RobotImagePlugin;
  QImage image(64, 8, QImage::Format_RGBA8888);
  image.fill(QColor(10, 200, 30, 255));
  // The right half is see-through.
  for (int y = 0; y < 8; y++) {
    for (int x = 32; x < 64; x++) {
      image.setPixelColor(x, y, QColor(0, 0, 0, 0));
    }
  }

  // Each side only shrinks if it has to.
  const QImage wide = RobotImagePlugin::FitInTexture(image, 16);
  EXPECT_EQ(QSize(16, 8), wide.size());
  EXPECT_EQ(QImage::Format_RGBA8888, wide.format());
  EXPECT_EQ(QColor(10, 200, 30, 255), wide.pixelColor(2, 4));
  EXPECT_EQ(0, wide.pixelColor(13, 4).alpha());
  EXPECT_EQ(QSize(4, 4), RobotImagePlugin::FitInTexture(image, 4).size());

  EXPECT_EQ(image, RobotImagePlugin::FitInTexture(image, 64));
}

TEST(ImageOverlay, CoversTheSizeAskedForOnAnyScreen)
{
  using mapviz_plugins::ImageOverlay;
  // It is measured in logical pixels, but took up as many device pixels, which
  // are smaller on a HiDPI display (#1255).
  const cv::Size2d size(320.0, 240.0);
  EXPECT_EQ(QRect(20, 10, 320, 240), ImageOverlay::DevicePixels(20.0, 10.0, size, 1.0));
  EXPECT_EQ(QRect(40, 20, 640, 480), ImageOverlay::DevicePixels(20.0, 10.0, size, 2.0));
  EXPECT_EQ(QRect(30, 15, 480, 360), ImageOverlay::DevicePixels(20.0, 10.0, size, 1.5));
  // It can start outside the canvas.
  EXPECT_EQ(QRect(-200, -20, 640, 480), ImageOverlay::DevicePixels(-100.0, -10.0, size, 2.0));
  EXPECT_EQ(QSize(1, 1), ImageOverlay::DevicePixels(0.0, 0.0, {0.2, 0.2}, 1.0).size());
}

TEST(ImageSize, LimitsTheDrawnSize)
{
  using mapviz_plugins::LimitDrawnSize;
  EXPECT_EQ(cv::Size2d(320.0, 240.5), LimitDrawnSize(320.0, 240.5));
  EXPECT_EQ(cv::Size2d(10000.0, 10000.0), LimitDrawnSize(10000.0, 10000.0));
  EXPECT_EQ(cv::Size2d(1.0, 1.0), LimitDrawnSize(0.0, 0.0));
  EXPECT_EQ(cv::Size2d(1.0, 1.0), LimitDrawnSize(-1.0, -1.0));
  EXPECT_EQ(cv::Size2d(20.0, 1.0), LimitDrawnSize(20.0, 0.2));

  // A 4 by 4000 image that keeps its aspect ratio, 10000 pixels wide, would
  // take 300 GB.
  EXPECT_EQ(cv::Size2d(10.0, 10000.0), LimitDrawnSize(10000.0, 10000000.0));
  EXPECT_EQ(cv::Size2d(10000.0, 5000.0), LimitDrawnSize(20000.0, 10000.0));
  EXPECT_EQ(cv::Size2d(1.0, 10000.0), LimitDrawnSize(1.0, 1e9));

  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(cv::Size2d(1.0, 1.0), LimitDrawnSize(nan, nan));
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_malformed_messages");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
