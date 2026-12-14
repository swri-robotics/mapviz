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
#ifndef MAPVIZ_PLUGINS__MARKER_LIFETIME_HPP_
#define MAPVIZ_PLUGINS__MARKER_LIFETIME_HPP_

#include <algorithm>
#include <cstdint>
#include <limits>

#include <builtin_interfaces/msg/duration.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>

namespace mapviz_plugins
{
/**
 * When a marker received at @p now with @p lifetime should disappear.
 *
 * A lifetime of 0 means the marker stays.  Any other lifetime counts from
 * @p now, plus 5 seconds of grace that some existing markers rely on.  The
 * sum is held to the range rclcpp::Time can store: adding a lifetime far
 * from 0 to the time threw, which left the marker half updated.
 */
inline rclcpp::Time MarkerExpireTime(
  const rclcpp::Time & now,
  const builtin_interfaces::msg::Duration & lifetime)
{
  const int64_t latest = rclcpp::Time::max().nanoseconds();
  const int64_t life = rclcpp::Duration(lifetime).nanoseconds();
  if (life == 0) {
    return rclcpp::Time(latest, now.get_clock_type());
  }
  const int64_t grace = 5'000'000'000;
  // Both terms are bounded by a 32-bit count of seconds, so neither sum below
  // can overflow int64_t.
  const int64_t expire = std::clamp<int64_t>(now.nanoseconds() + life + grace, 0, latest);
  return rclcpp::Time(expire, now.get_clock_type());
}
}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__MARKER_LIFETIME_HPP_
