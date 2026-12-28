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

#ifndef MAPVIZ__READ_SETTING_HPP_
#define MAPVIZ__READ_SETTING_HPP_

#include <yaml-cpp/yaml.h>

#include <functional>
#include <optional>
#include <stdexcept>
#include <string>

namespace mapviz
{
/// Called with the key of a setting that can't be read, and why it can't.
using ReportSettingFunction =
  std::function<void (const std::string & key, const std::string & reason)>;

/**
 * Thrown for a display that was loaded without some of its settings, because
 * they can't be read.  Its message lists them.
 */
class UnreadableSettings : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

/**
 * Reads the setting @p key of a config as a @p T.
 *
 * A missing setting gives nothing.  So does one that can't be read as a
 * @p T, such as a word where a number belongs or a number too big for a
 * float; it is reported, and the caller goes on to the config's other
 * settings instead of dropping the rest of the config.
 *
 * @param[in] config The config's settings.
 * @param[in] key    The setting to read.
 * @param[in] report Called if the setting is there, but can't be read.
 * @return The setting's value, if it is there and can be read.
 */
template<typename T>
std::optional<T> ReadSetting(
  const YAML::Node & config,
  const std::string & key,
  const ReportSettingFunction & report)
{
  try {
    const YAML::Node value = config[key];
    if (!value) {
      return std::nullopt;
    }
    return value.as<T>();
  } catch (const YAML::Exception & e) {
    report(key, e.what());
    return std::nullopt;
  }
}
}  // namespace mapviz

#endif  // MAPVIZ__READ_SETTING_HPP_
