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

#ifndef MAPVIZ__DISPLAY_LOADER_HPP_
#define MAPVIZ__DISPLAY_LOADER_HPP_

#include <yaml-cpp/yaml.h>

#include <QMessageBox>
#include <QWidget>

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/logger.hpp>  // IWYU pragma: keep
#include <rclcpp/rclcpp.hpp>

namespace mapviz
{
/// One entry of a config file's "displays" list.
struct DisplaySpec
{
  std::string type;
  std::string name;
  bool visible = true;
  bool collapsed = false;
  YAML::Node config;
};

/// Creates and configures one display.  May throw to report that it failed.
using LoadDisplayFunction = std::function<void (const DisplaySpec & display)>;
using SaveDisplayConfigFunction = std::function<void (YAML::Emitter & emitter)>;

/**
 * Runs @p load, which creates or configures one display, and describes
 * whatever it throws instead of letting it escape.
 *
 * Plugins read their settings with yaml-cpp's typed conversions, which throw
 * on a value of the wrong type, such as a word where a number belongs.
 * Displays are loaded on the GUI thread, where an exception would end the
 * event loop, so everything that loads one goes through this.
 *
 * @param[in] load Creates or configures one display.
 * @return Why @p load failed, such as "failed with a YAML error: ...", or
 *         nothing if it didn't throw.
 */
std::optional<std::string> TryLoadDisplay(const std::function<void()> & load);

/**
 * Whether a remove_mapviz_display request asks for a display.
 *
 * @param[in] name        The display's name.
 * @param[in] type        The display's plugin type.
 * @param[in] wanted_name The name the request asks for.
 * @param[in] wanted_type The plugin type the request asks for, or empty for
 *                        any type.
 */
bool IsRequestedDisplay(
  const std::string & name,
  const std::string & type,
  const std::string & wanted_name,
  const std::string & wanted_type);

/**
 * Loads every entry of a config file's "displays" list with @p load_display.
 *
 * Each display is loaded on its own: whatever one of them throws is logged
 * and recorded, and the rest are still loaded.  Missing settings fall back to
 * what a new display gets (visible, not collapsed, named after its type, and
 * an empty config); only a display with no type fails, since there is nothing
 * to create.
 *
 * @param[in] displays     The "displays" node of a config file.
 * @param[in] load_display Creates and configures one display.
 * @param[in] logger       Where failures are logged, with their details.
 * @return One entry per display that failed, suitable for showing the user.
 */
std::vector<std::string> LoadDisplays(
  const YAML::Node & displays,
  const LoadDisplayFunction & load_display,
  const rclcpp::Logger & logger);

/**
 * Reads the setting @p key of a config as a @p T.
 *
 * A missing setting gives nothing.  So does one that can't be read as a
 * @p T, such as a word where a number belongs or a number too big for a
 * float; it is logged, and the caller goes on to the config's other settings
 * instead of dropping the rest of the config.
 *
 * @param[in] config The config's settings.
 * @param[in] key    The setting to read.
 * @param[in] logger Where a setting that can't be read is logged.
 * @return The setting's value, if it is there and can be read.
 */
template<typename T>
std::optional<T> ReadSetting(
  const YAML::Node & config,
  const std::string & key,
  const rclcpp::Logger & logger)
{
  const YAML::Node value = config[key];
  if (!value) {
    return std::nullopt;
  }
  try {
    return value.as<T>();
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(logger, "Ignoring the config's %s: %s", key.c_str(), e.what());
    return std::nullopt;
  }
}

/**
 * Reads a config file.
 *
 * An empty file is an empty config.  A file that is missing, can't be read,
 * isn't valid YAML, or doesn't hold a map of settings is logged and gives
 * nothing, so the caller can keep its current config.
 *
 * @param[in] filename The config file.
 * @param[in] logger   Where problems are logged, with their details.
 * @return The config's settings, if the file could be read.
 */
std::optional<YAML::Node> LoadConfigFile(
  const std::string & filename,
  const rclcpp::Logger & logger);

/**
 * Writes a config file, replacing the one there only once all of it has been
 * written.
 *
 * If it can't be written, as when the disk is full, that is logged and the
 * file that was there stays as it was.
 *
 * @param[in] filename The config file.
 * @param[in] config   What to write to it.
 * @param[in] logger   Where problems are logged.
 * @return True if the file was written.
 */
bool SaveConfigFile(
  const std::string & filename,
  const std::string & config,
  const rclcpp::Logger & logger);

/**
 * Captures a display's current settings the way a config file stores them,
 * so they can be loaded into a new display.
 *
 * The settings are written out and read back exactly as saving and loading a
 * config file would, so the copy is read by the same code that reads a
 * display from a file.
 *
 * @param[in] display     The display's type, name, visibility and collapsed
 *                        state.  Its config is ignored.
 * @param[in] save_config Writes the plugin's own settings into the display's
 *                        config map.
 * @return The display, with a config holding what @p save_config wrote.
 * @throws YAML::Exception if @p save_config leaves the emitter in an error state
 *         or writes something that can't be read back.
 */
DisplaySpec CopyDisplay(
  const DisplaySpec & display,
  const SaveDisplayConfigFunction & save_config);
/**
 * Tells the user which displays in a config failed to load, and returns the
 * dialog that says so.
 *
 * The dialog is open when this returns, and deletes itself when closed.  It
 * must not run its own event loop, as QMessageBox::warning() does: a config
 * loads during startup, and while that loop ran, SIGINT couldn't end Mapviz
 * until someone closed the dialog.
 */
QMessageBox * ShowLoadFailures(QWidget * parent, const std::vector<std::string> & failures);

}  // namespace mapviz

#endif  // MAPVIZ__DISPLAY_LOADER_HPP_
