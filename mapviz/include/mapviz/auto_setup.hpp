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

#ifndef MAPVIZ__AUTO_SETUP_HPP_
#define MAPVIZ__AUTO_SETUP_HPP_

#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <mapviz/display_loader.hpp>

namespace mapviz
{
/// The frames the Auto button chooses.  Either is empty if nothing fits.
struct AutoFrames
{
  std::optional<std::string> fixed;
  std::optional<std::string> target;
};

/**
 * Chooses the fixed and target frames from the names that ROS robots usually
 * give their frames (see REP 105).
 *
 * The target frame is base_link or base_footprint, so that the view follows the
 * robot.  The fixed frame is map or odom, whichever comes first and is connected
 * to the target frame, or else the root of the target frame's tree.  Names in a
 * namespace, such as robot1/base_link, are used if there are none without one.
 *
 * @param[in] parents Every TF frame, with its parent, or an empty string for a
 *                    frame without one.
 */
AutoFrames ChooseFrames(const std::map<std::string, std::string> & parents);

/**
 * The fixed frame to use until one is set: the one from ChooseFrames(), or if
 * nothing fits, @p current, or the first frame if that is empty too.
 *
 * TF's frames arrive over time, so this can change as they do.
 *
 * @return An empty string if there are no frames.
 */
std::string DefaultFixedFrame(
  const std::map<std::string, std::string> & parents, const std::string & current);

/// A topic that something publishes.
struct PublishedTopic
{
  std::string name;
  std::string type;
  /// Whether every publisher is reliable.
  bool is_reliable = true;
  /// Whether every publisher keeps its last messages for new subscribers.
  bool is_transient_local = false;
};

/// The plugin type and full topic name of a display.
using ShownTopic = std::pair<std::string, std::string>;

/// Whether the Auto button adds displays of a plugin type.
bool IsAutoDisplayType(const std::string & plugin_type);

/// The plugin that shows maps.
constexpr std::string_view MAP_PLUGIN_TYPE = "mapviz_plugins/tile_map";

/// The map that the Auto button adds, from a source that doesn't need an API key.
DisplaySpec MapDisplay();

/**
 * The displays that the Auto button adds: one for each point cloud, path, route
 * and GPS fix that isn't hidden or in @p shown.  Point clouds come first, so that
 * the others are drawn on top.
 *
 * Each display subscribes with a QoS that all of its topic's publishers support.
 * Point clouds are colored by height, and each other kind has a color of its own.
 */
std::vector<DisplaySpec> ChooseDisplays(
  const std::vector<PublishedTopic> & topics, std::set<ShownTopic> shown);
}  // namespace mapviz

#endif  // MAPVIZ__AUTO_SETUP_HPP_
