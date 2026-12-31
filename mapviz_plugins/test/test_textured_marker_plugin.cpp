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
#include <QLabel>
#include <QOpenGLWidget>
#include <QSlider>
#include <QString>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <marti_visualization_msgs/msg/textured_marker.hpp>
#include <mapviz/texture.hpp>
#include <mapviz_plugins/textured_marker_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include "swri_transform_util/transform_manager.h"
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include "ui_textured_marker_config.h"  // NOLINT(build/include_subdir)

using marti_visualization_msgs::msg::TexturedMarker;

namespace
{
rclcpp::Node::SharedPtr g_node;

/// A 2 by 1 BGR image marker in the map frame, which is also the display's
/// target frame, so it needs no transform.
TexturedMarker Marker(int32_t id = 1, int32_t lifetime_seconds = 0)
{
  TexturedMarker marker;
  marker.header.frame_id = "map";
  marker.ns = "test";
  marker.id = id;
  marker.action = TexturedMarker::ADD;
  marker.lifetime.sec = lifetime_seconds;
  marker.pose.orientation.w = 1.0;
  marker.resolution = 1.0;
  marker.alpha = 1.0f;
  marker.image.encoding = sensor_msgs::image_encodings::BGR8;
  marker.image.width = 2;
  marker.image.height = 1;
  marker.image.step = 6;
  marker.image.data = {1, 2, 3, 4, 5, 6};
  return marker;
}

/// A texture that has the latest image, without needing OpenGL to make one.
class UploadedTexture : public mapviz::Texture
{
public:
  UploadedTexture()
  : Texture(Scaling::Sharp)
  {
    id_ = 7;
    current_ = true;
  }
};
}  // namespace

namespace mapviz_plugins
{
class TexturedMarkerPluginTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    plugin_.SetNode(*g_node);
    // Receiving a marker looks up its transform, which Mapviz normally makes
    // possible through Initialize().  That also needs an OpenGL context, so
    // hand over a transform manager and canvas directly.
    plugin_.tf_buf_ = std::make_shared<tf2_ros::Buffer>(g_node->get_clock());
    plugin_.tf_manager_ = std::make_shared<swri_transform_util::TransformManager>(
      g_node, plugin_.tf_buf_);
    plugin_.canvas_ = &canvas_;
    plugin_.SetTargetFrame("map");
  }

  /// Receives @p marker the way the subscription does.  This used to make and
  /// fill the OpenGL texture with no OpenGL context current (#1017).
  void Receive(const TexturedMarker & marker) {plugin_.ProcessMarker(marker);}

  bool Has(int32_t id) const
  {
    auto ns = plugin_.markers_.find("test");
    return ns != plugin_.markers_.end() && ns->second.count(id) == 1;
  }

  TexturedMarkerPlugin::MarkerData & Data(int32_t id) {return plugin_.markers_.at("test").at(id);}

  /// Stands in for Draw() making the marker's texture.
  void GiveTexture(int32_t id) {Data(id).texture_ = UploadedTexture();}

  /// Whether Draw() has an image to upload for the marker.
  bool WaitsForUpload(int32_t id)
  {
    return !Data(id).pixels_.empty() && Data(id).texture_.NeedsUpload();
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

  /// Whether TF still knows where "odom" was at @p time.
  bool HasOdomAt(const rclcpp::Time & time) const
  {
    return plugin_.tf_buf_->canTransform(
      "odom", "map", tf2::TimePoint(std::chrono::nanoseconds(time.nanoseconds())), nullptr);
  }

  /// Works out where markers are drawn, as is done before each frame.
  void Transform() {plugin_.Transform();}

  std::string Status() const {return plugin_.ui_.status->text().toStdString();}

  float DrawnAlpha(int32_t id) {return plugin_.DrawnAlpha(Data(id));}

  void MoveAlphaSlider(int position) {plugin_.ui_.alphaSlide->setValue(position);}

  /// Shows the status that Draw() ends with.
  void Report() {plugin_.ReportDrawnMarkers();}

  /// The number of textures that Draw() has yet to delete.
  size_t Released() const {return plugin_.textures_to_delete_.size();}

  void ReleaseGl() {plugin_.ReleaseGl();}

  rclcpp::Time Now() {return plugin_.Now();}

  void RemoveExpired(const rclcpp::Time & now) {plugin_.RemoveExpiredMarkers(now);}

  void ClearHistory() {plugin_.ClearHistory();}

  void ChangeTopic(const std::string & topic) {plugin_.connectCallback(topic, plugin_.qos_);}

  QOpenGLWidget canvas_;
  TexturedMarkerPlugin plugin_;
};
}  // namespace mapviz_plugins

using mapviz_plugins::TexturedMarkerPluginTest;

TEST_F(TexturedMarkerPluginTest, KeepsTheImageForDrawToUpload)
{
  Receive(Marker());

  auto & data = Data(1);
  EXPECT_FALSE(data.texture_.Exists());
  EXPECT_TRUE(WaitsForUpload(1));
  EXPECT_EQ(2, data.width_);
  EXPECT_EQ(1, data.height_);
  EXPECT_EQ((std::vector<uint8_t>{1, 2, 3, 4, 5, 6}), data.pixels_);
}

TEST_F(TexturedMarkerPluginTest, MarkerWithALifetimeExpires)
{
  // The lifetime used to count from time 0, and was compared with time 0, so
  // these markers were drawn forever (#1017).
  Receive(Marker(1, 1));
  Receive(Marker(2, 0));
  const rclcpp::Time now = Now();

  // A second of lifetime, plus the 5 s grace period markers get.
  const double left = (Data(1).expire_time - now).seconds();
  EXPECT_GT(left, 5.5);
  EXPECT_LE(left, 6.0);

  RemoveExpired(now + rclcpp::Duration::from_seconds(5.0));
  EXPECT_TRUE(Has(1));

  RemoveExpired(now + rclcpp::Duration::from_seconds(7.0));
  EXPECT_FALSE(Has(1));
  // Without a lifetime, a marker stays.
  EXPECT_TRUE(Has(2));
}

TEST_F(TexturedMarkerPluginTest, HandlesALifetimeFarFromZero)
{
  // Adding the lifetime to the time threw, which left a new marker with an
  // expiry time in another clock, so every frame after that threw as well.
  EXPECT_NO_THROW(Receive(Marker(1, std::numeric_limits<int32_t>::min())));
  EXPECT_NO_THROW(RemoveExpired(Now()));
  EXPECT_FALSE(Has(1));

  EXPECT_NO_THROW(Receive(Marker(2, std::numeric_limits<int32_t>::max())));
  EXPECT_NO_THROW(RemoveExpired(Now()));
  EXPECT_TRUE(Has(2));
}

TEST_F(TexturedMarkerPluginTest, ReleasesTexturesOfMarkersThatGo)
{
  // Dropping markers used to leave their textures behind (#1017).
  Receive(Marker(1, 1));
  Receive(Marker(2));
  Receive(Marker(3));
  GiveTexture(1);
  GiveTexture(2);
  GiveTexture(3);

  RemoveExpired(Now() + rclcpp::Duration::from_seconds(60.0));
  EXPECT_EQ(1u, Released());

  TexturedMarker remove = Marker(2);
  remove.action = TexturedMarker::DELETE;
  Receive(remove);
  EXPECT_EQ(2u, Released());

  ClearHistory();
  EXPECT_EQ(3u, Released());
  EXPECT_FALSE(Has(3));
}

TEST_F(TexturedMarkerPluginTest, ReleasesTexturesWhenTheTopicChanges)
{
  ChangeTopic("/textured_markers");
  Receive(Marker());
  GiveTexture(1);

  ChangeTopic("/other_textured_markers");
  EXPECT_EQ(1u, Released());
  EXPECT_FALSE(Has(1));
}

TEST_F(TexturedMarkerPluginTest, UploadsAnImageOfAnotherSize)
{
  Receive(Marker());
  GiveTexture(1);
  EXPECT_FALSE(WaitsForUpload(1));

  TexturedMarker other = Marker();
  other.image.width = 1;
  other.image.height = 3;
  other.image.step = 3;
  other.image.data = {1, 2, 3, 4, 5, 6, 7, 8, 9};
  Receive(other);

  EXPECT_TRUE(WaitsForUpload(1));
  EXPECT_EQ(1, Data(1).width_);
  EXPECT_EQ(3, Data(1).height_);
  EXPECT_EQ((std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 7, 8, 9}), Data(1).pixels_);
  // It goes in the texture that the marker has.
  EXPECT_TRUE(Data(1).texture_.Exists());
  EXPECT_EQ(0u, Released());
}

TEST_F(TexturedMarkerPluginTest, KeepsOnlyThePixelsOfTheImage)
{
  // The texture was square, a power of two on the image's longer side, so
  // this 12 KiB image took a 192 MiB texture.
  TexturedMarker marker = Marker();
  marker.image.width = 4097;
  marker.image.step = 3 * 4097;
  marker.image.data = std::vector<uint8_t>(marker.image.step, 7);
  Receive(marker);

  ASSERT_TRUE(WaitsForUpload(1));
  EXPECT_EQ(4097, Data(1).width_);
  EXPECT_EQ(1, Data(1).height_);
  EXPECT_EQ(4097u * 3u, Data(1).pixels_.size());
}

TEST_F(TexturedMarkerPluginTest, UploadsAgainAfterReleasingItsTextures)
{
  // In a new OpenGL context, the markers were white until they were sent
  // again (#1336).
  Receive(Marker(1));
  Receive(Marker(2));
  GiveTexture(1);
  GiveTexture(2);
  ClearHistory();
  Receive(Marker(1));
  GiveTexture(1);
  ASSERT_FALSE(WaitsForUpload(1));

  ReleaseGl();
  EXPECT_TRUE(WaitsForUpload(1));
  EXPECT_FALSE(Data(1).texture_.Exists());
  EXPECT_EQ(0u, Released());
}

TEST_F(TexturedMarkerPluginTest, DropsAnImageWithTooLittleData)
{
  TexturedMarker marker = Marker();
  marker.image.data.resize(3);
  Receive(marker);
  EXPECT_FALSE(WaitsForUpload(1));
}

TEST_F(TexturedMarkerPluginTest, DropsAnImageWhoseSizeOverflows)
{
  // 2 * 2^31 * 3 wrapped around to 0 in 32 bits, so the empty data passed
  // the size check, and the width, negative as an int32_t, made a 1 by 1
  // texture that rows 6 GiB long were then copied into.
  TexturedMarker marker = Marker();
  marker.image.width = 0x80000000u;
  marker.image.height = 2;
  marker.image.step = 0;
  marker.image.data.clear();
  Receive(marker);
  EXPECT_TRUE(Data(1).pixels_.empty());
}

TEST_F(TexturedMarkerPluginTest, DropsAnImageWithAStepShorterThanARow)
{
  TexturedMarker marker = Marker();
  marker.image.step = 2;
  marker.image.data.resize(2);
  Receive(marker);
  EXPECT_FALSE(WaitsForUpload(1));
}

TEST_F(TexturedMarkerPluginTest, ReadsRowsAtTheImageStep)
{
  // Rows used to be read width * 3 bytes apart, whatever the step.
  TexturedMarker marker = Marker();
  marker.image.height = 2;
  marker.image.step = 8;
  marker.image.data = {1, 2, 3, 4, 5, 6, 0, 0, 7, 8, 9, 10, 11, 12, 0, 0};
  Receive(marker);

  ASSERT_TRUE(WaitsForUpload(1));
  ASSERT_EQ(2, Data(1).width_);
  ASSERT_EQ(2, Data(1).height_);
  EXPECT_EQ(
    (std::vector<uint8_t>{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}), Data(1).pixels_);
}

TEST_F(TexturedMarkerPluginTest, DropsTheTextureForAnUnsupportedEncoding)
{
  // The first image waits for Draw() to upload it when the second arrives.
  Receive(Marker());
  GiveTexture(1);
  Receive(Marker());
  ASSERT_TRUE(WaitsForUpload(1));

  TexturedMarker unsupported = Marker();
  unsupported.image.encoding = "rgb8";
  unsupported.image.width = 16;
  unsupported.image.height = 32;
  unsupported.image.step = 48;
  unsupported.image.data = std::vector<uint8_t>(48 * 32, 7);
  Receive(unsupported);

  // Nothing is left for Draw() to upload, so it can't read 16 by 32 pixels
  // from an empty buffer.
  EXPECT_TRUE(Data(1).pixels_.empty());
  EXPECT_FALSE(Data(1).texture_.Exists());
  EXPECT_EQ(1u, Released());

  // A drawable image afterwards gets a texture again.
  Receive(Marker());
  EXPECT_TRUE(WaitsForUpload(1));
  EXPECT_EQ((std::vector<uint8_t>{1, 2, 3, 4, 5, 6}), Data(1).pixels_);
}

TEST_F(TexturedMarkerPluginTest, DrawsAMarkerThatArrivedBeforeItsTransform)
{
  // It got a position once TF had the transform, but was still not drawn, so
  // an image that is only sent once stayed missing (#1220).
  plugin_.SetUseLatestTransforms(true);
  plugin_.SetTargetFrame("odom");
  Receive(Marker());
  EXPECT_FALSE(Data(1).transformed);
  EXPECT_EQ("No transform between map and odom", Status());

  MoveOdom(10.0);
  Transform();
  EXPECT_TRUE(Data(1).transformed);
  // The left edge of the 2 m wide image.
  EXPECT_DOUBLE_EQ(-11.0, Data(1).transformed_quad_.at(0).x());
}

TEST_F(TexturedMarkerPluginTest, HidesAMarkerThatLosesItsTransform)
{
  // It was drawn where it had been in the last frame, without an error.
  for (const bool use_latest : {true, false}) {
    plugin_.SetUseLatestTransforms(use_latest);
    plugin_.SetTargetFrame("map");
    Receive(Marker());
    ASSERT_TRUE(Data(1).transformed);

    plugin_.SetTargetFrame("nowhere");
    EXPECT_FALSE(Data(1).transformed);
    EXPECT_EQ("No transform between map and nowhere", Status());

    plugin_.SetTargetFrame("map");
    EXPECT_TRUE(Data(1).transformed);
  }
}

TEST_F(TexturedMarkerPluginTest, KeepsAMarkerFromBeforeTheOldestTransform)
{
  // Without the latest transforms, a marker is placed by the transform at its
  // own time, which TF only keeps for some seconds.  An image that is only
  // sent once has to stay after that.
  plugin_.SetUseLatestTransforms(false);
  plugin_.SetTargetFrame("odom");
  TexturedMarker marker = Marker();
  const rclcpp::Time stamp = Now() - rclcpp::Duration::from_seconds(5.0);
  marker.header.stamp = stamp;
  MoveOdom(10.0, stamp);
  Receive(marker);
  ASSERT_TRUE(Data(1).transformed);

  // Some versions of TF only drop old transforms when another one arrives.
  MoveOdom(20.0, stamp + rclcpp::Duration::from_seconds(60.0));
  MoveOdom(20.0, stamp + rclcpp::Duration::from_seconds(61.0));
  ASSERT_FALSE(HasOdomAt(stamp));
  Transform();
  EXPECT_TRUE(Data(1).transformed);
  EXPECT_DOUBLE_EQ(-11.0, Data(1).transformed_quad_.at(0).x());

  // But not when its place in a new fixed frame can't be found.
  plugin_.SetTargetFrame("nowhere");
  EXPECT_FALSE(Data(1).transformed);
}

TEST_F(TexturedMarkerPluginTest, DoesNotKeepTheOldPlaceForANewMarker)
{
  plugin_.SetUseLatestTransforms(false);
  Receive(Marker());
  ASSERT_TRUE(Data(1).transformed);

  TexturedMarker replacement = Marker();
  replacement.header.frame_id = "nowhere";
  Receive(replacement);
  EXPECT_FALSE(Data(1).transformed);
}

TEST_F(TexturedMarkerPluginTest, AppliesTheMarkersAlphaAndTheSliders)
{
  // The slider's replaced the marker's (#1257).
  TexturedMarker marker = Marker();
  marker.alpha = 0.5f;
  Receive(marker);
  EXPECT_FLOAT_EQ(0.5f, DrawnAlpha(1));
  // The slider goes from 5 to 25.
  MoveAlphaSlider(10);
  EXPECT_FLOAT_EQ(0.2f, DrawnAlpha(1));

  MoveAlphaSlider(25);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<std::pair<float, float>> alphas = {
    {1.0f, 1.0f}, {3.0f, 1.0f}, {0.0f, 0.0f}, {-1.0f, 0.0f}, {nan, 0.0f}};
  for (const auto & [alpha, drawn] : alphas) {
    marker.alpha = alpha;
    Receive(marker);
    EXPECT_FLOAT_EQ(drawn, DrawnAlpha(1)) << alpha;
  }
}

TEST_F(TexturedMarkerPluginTest, SaysWhenAMarkerIsInvisible)
{
  // A publisher that doesn't set the alpha sends 0.
  Receive(Marker(1));
  GiveTexture(1);
  Report();
  EXPECT_EQ("OK", Status());

  TexturedMarker unset = Marker(2);
  unset.alpha = 0.0f;
  Receive(unset);
  GiveTexture(2);
  Report();
  EXPECT_EQ("Marker test/2 can't be seen, because its alpha is 0", Status());

  Receive(Marker(2));
  GiveTexture(2);
  Report();
  EXPECT_EQ("OK", Status());

  // A missing transform is still reported instead.
  TexturedMarker lost = Marker(3);
  lost.alpha = 0.0f;
  lost.header.frame_id = "nowhere";
  Receive(lost);
  Report();
  EXPECT_EQ("No transform between nowhere and map", Status());
}

TEST_F(TexturedMarkerPluginTest, TakesAnUnsetOrientationAsNoRotation)
{
  // It gave corners at NaN, so the marker wasn't drawn (#1257).
  TexturedMarker marker = Marker();
  marker.pose.orientation.w = 0.0;
  marker.pose.position.x = 5.0;
  Receive(marker);

  // The 2 m by 1 m image, from its top left to its bottom right corner.
  const std::vector<tf2::Vector3> & quad = Data(1).transformed_quad_;
  ASSERT_EQ(6u, quad.size());
  EXPECT_DOUBLE_EQ(4.0, quad[0].x());
  EXPECT_DOUBLE_EQ(0.5, quad[0].y());
  EXPECT_DOUBLE_EQ(6.0, quad[2].x());
  EXPECT_DOUBLE_EQ(-0.5, quad[2].y());
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_textured_marker_plugin");

  testing::InitGoogleTest(&argc, argv);
  int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
