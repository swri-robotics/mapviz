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
#include <yaml-cpp/yaml.h>

#include <initializer_list>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/auto_setup.hpp>
#include <mapviz/display_loader.hpp>
#include <rclcpp/rclcpp.hpp>

namespace
{
using mapviz::AutoFrames;
using mapviz::ChooseDisplays;
using mapviz::ChooseFrames;
using mapviz::DisplaySpec;
using mapviz::PublishedTopic;

using Frame = std::optional<std::string>;

constexpr char POINT_CLOUD[] = "sensor_msgs/msg/PointCloud2";
constexpr char PATH[] = "nav_msgs/msg/Path";
constexpr char ROUTE[] = "marti_nav_msgs/msg/Route";

PublishedTopic Topic(const std::string & name, const std::string & type)
{
  PublishedTopic topic;
  topic.name = name;
  topic.type = type;
  return topic;
}

std::vector<std::string> Names(const std::vector<DisplaySpec> & displays)
{
  std::vector<std::string> names;
  for (const DisplaySpec & display : displays) {
    names.push_back(display.name);
  }
  return names;
}
}  // namespace

TEST(ChooseFrames, UsesTheStandardNames)
{
  const AutoFrames frames = ChooseFrames(
    {{"earth", ""}, {"map", "earth"}, {"odom", "map"}, {"base_link", "odom"},
      {"lidar", "base_link"}});
  EXPECT_EQ(Frame("map"), frames.fixed);
  EXPECT_EQ(Frame("base_link"), frames.target);
}

TEST(ChooseFrames, UsesOdomWithoutAMap)
{
  const AutoFrames frames = ChooseFrames(
    {{"odom", ""}, {"base_footprint", "odom"}, {"camera", "base_footprint"}});
  EXPECT_EQ(Frame("odom"), frames.fixed);
  EXPECT_EQ(Frame("base_footprint"), frames.target);
}

TEST(ChooseFrames, SkipsAMapThatIsNotConnectedToTheRobot)
{
  // Before the robot has been localized, nothing connects map to odom.
  const AutoFrames frames = ChooseFrames(
    {{"map", ""}, {"origin", "map"}, {"odom", ""}, {"base_link", "odom"}});
  EXPECT_EQ(Frame("odom"), frames.fixed);
  EXPECT_EQ(Frame("base_link"), frames.target);
}

TEST(ChooseFrames, FallsBackToTheRootOfTheRobotsTree)
{
  AutoFrames frames = ChooseFrames({{"world", ""}, {"base_link", "world"}, {"map", ""}});
  EXPECT_EQ(Frame("world"), frames.fixed);
  EXPECT_EQ(Frame("base_link"), frames.target);

  frames = ChooseFrames({{"base_link", ""}, {"lidar", "base_link"}});
  EXPECT_EQ(Frame("base_link"), frames.fixed);
}

TEST(ChooseFrames, UsesNamesInANamespace)
{
  AutoFrames frames = ChooseFrames(
    {{"map", ""}, {"robot1/odom", "map"}, {"robot1/base_link", "robot1/odom"},
      {"robot2/odom", "map"}, {"robot2/base_link", "robot2/odom"}});
  EXPECT_EQ(Frame("map"), frames.fixed);
  EXPECT_EQ(Frame("robot1/base_link"), frames.target);

  // The odom frame has to be the same robot's.
  frames = ChooseFrames(
    {{"a/odom", ""}, {"b/odom", ""}, {"b/base_link", "b/odom"}});
  EXPECT_EQ(Frame("b/odom"), frames.fixed);
  EXPECT_EQ(Frame("b/base_link"), frames.target);

  // Only whole names count.
  frames = ChooseFrames({{"costmap", ""}, {"my_base_link", "costmap"}});
  EXPECT_FALSE(frames.fixed);
  EXPECT_FALSE(frames.target);
}

TEST(ChooseFrames, UsesAMapWithoutARobot)
{
  const AutoFrames frames = ChooseFrames({{"map", ""}, {"origin", "map"}});
  EXPECT_EQ(Frame("map"), frames.fixed);
  EXPECT_FALSE(frames.target);
}

TEST(ChooseFrames, ChoosesNothingWithoutKnownFrames)
{
  for (const std::map<std::string, std::string> & parents :
    {std::map<std::string, std::string>{}, {{"a", ""}, {"b", "a"}}})
  {
    const AutoFrames frames = ChooseFrames(parents);
    EXPECT_FALSE(frames.fixed);
    EXPECT_FALSE(frames.target);
  }
}

TEST(ChooseFrames, SurvivesALoop)
{
  const AutoFrames frames = ChooseFrames({{"base_link", "a"}, {"a", "base_link"}});
  EXPECT_TRUE(frames.fixed);
  EXPECT_EQ(Frame("base_link"), frames.target);
}

TEST(DefaultFixedFrame, ImprovesAsFramesArrive)
{
  using mapviz::DefaultFixedFrame;
  EXPECT_EQ("", DefaultFixedFrame({}, ""));
  // The sensors' static transforms come first.
  EXPECT_EQ("base_link", DefaultFixedFrame({{"base_link", ""}, {"a_lidar", "base_link"}}, ""));
  EXPECT_EQ("odom", DefaultFixedFrame({{"base_link", "odom"}, {"odom", ""}}, "base_link"));
  EXPECT_EQ(
    "map", DefaultFixedFrame({{"base_link", "odom"}, {"map", ""}, {"odom", "map"}}, "odom"));
}

TEST(DefaultFixedFrame, StaysPutWithoutKnownFrames)
{
  using mapviz::DefaultFixedFrame;
  EXPECT_EQ("b", DefaultFixedFrame({{"b", ""}, {"c", "b"}}, ""));
  EXPECT_EQ("b", DefaultFixedFrame({{"a", ""}, {"b", ""}, {"c", "b"}}, "b"));
}

TEST(ChooseDisplays, ShowsPointCloudsBelowPathsAndRoutes)
{
  const std::vector<DisplaySpec> displays = ChooseDisplays(
    {Topic("/a_route", ROUTE), Topic("/b_plan", PATH), Topic("/front/points", POINT_CLOUD),
      Topic("/image", "sensor_msgs/msg/Image"), Topic("/rear/points", POINT_CLOUD)}, {});

  ASSERT_EQ(
    (std::vector<std::string>{"/front/points", "/rear/points", "/b_plan", "/a_route"}),
    Names(displays));
  EXPECT_EQ("mapviz_plugins/pointcloud2", displays[0].type);
  EXPECT_EQ("/front/points", displays[0].config["topic"].as<std::string>());
  EXPECT_EQ("mapviz_plugins/path", displays[2].type);
  EXPECT_EQ("/b_plan", displays[2].config["topic"].as<std::string>());
  EXPECT_TRUE(displays[2].config["qos_reliability"]);
  EXPECT_EQ("mapviz_plugins/route", displays[3].type);
  EXPECT_EQ("/a_route", displays[3].config["topic"].as<std::string>());
  for (const DisplaySpec & display : displays) {
    EXPECT_TRUE(display.visible);
    EXPECT_TRUE(mapviz::IsAutoDisplayType(display.type));
  }
  EXPECT_FALSE(mapviz::IsAutoDisplayType("mapviz_plugins/image"));
}

TEST(ChooseDisplays, ShowsEachKindOfGpsFix)
{
  const std::vector<DisplaySpec> displays = ChooseDisplays(
    {Topic("/fix", "sensor_msgs/msg/NavSatFix"), Topic("/extended_fix", "gps_msgs/msg/GPSFix"),
      Topic("/gnss_fix", "gps_msgs/msg/GNSSFix"), Topic("/a_route", ROUTE)}, {});

  // On top of the route.
  ASSERT_EQ(
    (std::vector<std::string>{"/a_route", "/gnss_fix", "/extended_fix", "/fix"}),
    Names(displays));
  EXPECT_EQ("mapviz_plugins/gps", displays[1].type);
  EXPECT_EQ("mapviz_plugins/gps", displays[2].type);
  EXPECT_EQ("mapviz_plugins/navsat", displays[3].type);
  EXPECT_EQ("/fix", displays[3].config["topic"].as<std::string>());
  for (const DisplaySpec & display : displays) {
    EXPECT_TRUE(mapviz::IsAutoDisplayType(display.type));
  }
}

TEST(ChooseDisplays, ColorsPointCloudsByHeight)
{
  const std::vector<DisplaySpec> displays =
    ChooseDisplays({Topic("/points", POINT_CLOUD), Topic("/plan", PATH)}, {});
  ASSERT_EQ(2u, displays.size());
  const YAML::Node points = displays[0].config;
  EXPECT_EQ("z", points["color_transformer"].as<std::string>());
  EXPECT_TRUE(points["use_rainbow"].as<bool>());
  // The heights aren't known, so the range has to come from the cloud.
  EXPECT_TRUE(points["use_automaxmin"].as<bool>());
  const YAML::Node path = displays[1].config;
  EXPECT_FALSE(path["color_transformer"]);
}

TEST(ChooseDisplays, GivesEachKindOfLineItsOwnColor)
{
  const std::vector<DisplaySpec> displays = ChooseDisplays(
    {Topic("/plan", PATH), Topic("/route", ROUTE), Topic("/gps", "gps_msgs/msg/GPSFix"),
      Topic("/fix", "sensor_msgs/msg/NavSatFix")}, {});
  ASSERT_EQ(4u, displays.size());
  std::set<std::string> colors;
  for (const DisplaySpec & display : displays) {
    const YAML::Node config = display.config;
    ASSERT_TRUE(config["color"]) << display.type;
    colors.insert(config["color"].as<std::string>());
  }
  EXPECT_EQ(displays.size(), colors.size());
}

TEST(MapDisplay, UsesASourceWithoutAnApiKey)
{
  const DisplaySpec map = mapviz::MapDisplay();
  EXPECT_EQ("mapviz_plugins/tile_map", map.type);
  EXPECT_TRUE(map.visible);
  EXPECT_EQ("OpenStreetMap", map.config["source"].as<std::string>());
}

TEST(ChooseDisplays, SkipsTopicsThatAreShown)
{
  const std::vector<PublishedTopic> topics = {
    Topic("/points", POINT_CLOUD), Topic("/other", POINT_CLOUD), Topic("/route", ROUTE)};
  EXPECT_EQ(
    std::vector<std::string>{"/other"},
    Names(
      ChooseDisplays(
        topics,
        {{"mapviz_plugins/pointcloud2", "/points"}, {"mapviz_plugins/route", "/route"},
          // Another kind of display with the topic's name doesn't show it.
          {"mapviz_plugins/route", "/other"}})));
}

TEST(ChooseDisplays, ShowsATopicWithTwoTypesOnce)
{
  EXPECT_EQ(
    std::vector<std::string>{"/gps"},
    Names(
      ChooseDisplays(
        {Topic("/gps", "gps_msgs/msg/GPSFix"), Topic("/gps", "gps_msgs/msg/GNSSFix")}, {})));
}

TEST(ChooseDisplays, SkipsHiddenTopics)
{
  EXPECT_EQ(
    (std::vector<std::string>{"/lidar/points", "/my_lidar_points"}),
    Names(
      ChooseDisplays(
        {Topic("/lidar/points", POINT_CLOUD), Topic("/lidar/points/_buf_cpu", POINT_CLOUD),
          Topic("/_hidden/points", POINT_CLOUD), Topic("/my_lidar_points", POINT_CLOUD)}, {})));
}

TEST(ChooseDisplays, MatchesThePublishersQos)
{
  // A route published once is only seen by a display that asks for it, and a
  // reliable display gets nothing from a best effort lidar.
  PublishedTopic points = Topic("/points", POINT_CLOUD);
  points.is_reliable = false;
  PublishedTopic route = Topic("/route", ROUTE);
  route.is_transient_local = true;

  const std::vector<DisplaySpec> displays = ChooseDisplays({points, route}, {});
  ASSERT_EQ(2u, displays.size());
  const YAML::Node points_config = displays[0].config;
  EXPECT_EQ(
    static_cast<int>(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT),
    points_config["qos_reliability"].as<int>());
  EXPECT_EQ(
    static_cast<int>(RMW_QOS_POLICY_DURABILITY_VOLATILE),
    points_config["qos_durability"].as<int>());
  const YAML::Node route_config = displays[1].config;
  EXPECT_EQ(
    static_cast<int>(RMW_QOS_POLICY_RELIABILITY_RELIABLE),
    route_config["routeqos_reliability"].as<int>());
  EXPECT_EQ(
    static_cast<int>(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
    route_config["routeqos_durability"].as<int>());
}
