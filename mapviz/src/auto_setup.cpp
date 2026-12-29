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

#include <mapviz/auto_setup.hpp>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include <mapviz/display_loader.hpp>
#include <rclcpp/rclcpp.hpp>

namespace mapviz
{
namespace
{
/// Which display shows a type of message.
struct AutoDisplay
{
  std::string_view message_type;
  std::string_view plugin_type;
  /// What the display's QoS settings start with in its config.
  std::string_view qos_prefix;
  /// Tells lines of different kinds apart.  Empty for point clouds, whose color
  /// shows their height.
  std::string_view color;
};

constexpr std::string_view POINT_CLOUD_PLUGIN_TYPE = "mapviz_plugins/pointcloud2";

/// In the order they are drawn.
constexpr AutoDisplay AUTO_DISPLAYS[] = {
  {"sensor_msgs/msg/PointCloud2", POINT_CLOUD_PLUGIN_TYPE, "", ""},
  {"nav_msgs/msg/Path", "mapviz_plugins/path", "", "#0072b2"},
  {"marti_nav_msgs/msg/Route", "mapviz_plugins/route", "route", "#2fbf4a"},
  {"gps_msgs/msg/GNSSFix", "mapviz_plugins/gps", "", "#d55e00"},
  {"gps_msgs/msg/GPSFix", "mapviz_plugins/gps", "", "#d55e00"},
  {"sensor_msgs/msg/NavSatFix", "mapviz_plugins/navsat", "", "#8e24aa"},
};

constexpr std::string_view FIXED_FRAMES[] = {"map", "odom"};
constexpr std::string_view TARGET_FRAMES[] = {"base_link", "base_footprint"};

/// The frames called @p name, starting with the one that has no namespace.
std::vector<std::string> FramesNamed(
  const std::map<std::string, std::string> & parents, std::string_view name)
{
  std::vector<std::string> frames;
  if (parents.count(std::string(name)) > 0) {
    frames.emplace_back(name);
  }
  const std::string suffix = "/" + std::string(name);
  for (const auto & [frame, parent] : parents) {
    if (frame.size() > suffix.size() &&
      frame.compare(frame.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      frames.push_back(frame);
    }
  }
  return frames;
}

/// The frame at the top of @p frame's tree.
std::string Root(const std::map<std::string, std::string> & parents, std::string frame)
{
  // TF can briefly hold a loop, so don't take more steps than there are frames.
  for (size_t i = 0; i < parents.size(); i++) {
    const auto found = parents.find(frame);
    if (found == parents.end() || found->second.empty()) {
      break;
    }
    frame = found->second;
  }
  return frame;
}
}  // namespace

AutoFrames ChooseFrames(const std::map<std::string, std::string> & parents)
{
  AutoFrames chosen;
  for (const std::string_view name : TARGET_FRAMES) {
    const std::vector<std::string> frames = FramesNamed(parents, name);
    if (!frames.empty()) {
      chosen.target = frames.front();
      break;
    }
  }

  // A map that isn't connected to the robot, as before it has been localized,
  // can't show anything on the robot.
  std::optional<std::string> root;
  if (chosen.target) {
    root = Root(parents, *chosen.target);
  }
  for (const std::string_view name : FIXED_FRAMES) {
    for (const std::string & frame : FramesNamed(parents, name)) {
      if (!root || Root(parents, frame) == *root) {
        chosen.fixed = frame;
        return chosen;
      }
    }
  }
  chosen.fixed = root;
  return chosen;
}

std::string DefaultFixedFrame(
  const std::map<std::string, std::string> & parents, const std::string & current)
{
  if (const std::optional<std::string> fixed = ChooseFrames(parents).fixed) {
    return *fixed;
  }
  return current.empty() && !parents.empty() ? parents.begin()->first : current;
}

bool IsAutoDisplayType(const std::string & plugin_type)
{
  return std::any_of(
    std::begin(AUTO_DISPLAYS), std::end(AUTO_DISPLAYS),
    [&plugin_type](const AutoDisplay & display) {return display.plugin_type == plugin_type;});
}

DisplaySpec MapDisplay()
{
  DisplaySpec display;
  display.type = std::string(MAP_PLUGIN_TYPE);
  display.name = "map";
  display.collapsed = true;
  display.config["source"] = "OpenStreetMap";
  return display;
}

std::vector<DisplaySpec> ChooseDisplays(
  const std::vector<PublishedTopic> & topics, std::set<ShownTopic> shown)
{
  std::vector<DisplaySpec> displays;
  for (const AutoDisplay & display : AUTO_DISPLAYS) {
    for (const PublishedTopic & topic : topics) {
      const std::string plugin_type(display.plugin_type);
      if (topic.type != display.message_type) {
        continue;
      }
      // Hidden topics are for ROS's own use, such as the copy of a point cloud
      // topic that Lyrical publishes as <topic>/_buf_cpu.
      if (topic.name.find("/_") != std::string::npos) {
        continue;
      }
      // One display is enough for a topic with two types that it can show.
      if (!shown.emplace(plugin_type, topic.name).second) {
        continue;
      }
      DisplaySpec spec;
      spec.type = plugin_type;
      spec.name = topic.name;
      // There can be many, so leave room for them in the list.
      spec.collapsed = true;
      const std::string prefix(display.qos_prefix);
      spec.config["topic"] = topic.name;
      spec.config[prefix + "qos_reliability"] = static_cast<int>(
        topic.is_reliable ?
        RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
      spec.config[prefix + "qos_durability"] = static_cast<int>(
        topic.is_transient_local ?
        RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL : RMW_QOS_POLICY_DURABILITY_VOLATILE);
      if (!display.color.empty()) {
        spec.config["color"] = std::string(display.color);
      }
      if (display.plugin_type == POINT_CLOUD_PLUGIN_TYPE) {
        // Color by height, over the range of heights in the cloud.  The default
        // is all white, which is hard to see on a map.
        spec.config["color_transformer"] = "z";
        spec.config["use_rainbow"] = true;
        spec.config["use_automaxmin"] = true;
      }
      displays.push_back(spec);
    }
  }
  return displays;
}
}  // namespace mapviz
