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

#include <mapviz/display_loader.hpp>

#include <QIODevice>
#include <QMessageBox>
#include <QSaveFile>
#include <QString>
#include <Qt>
#include <QWidget>

#include <cstddef>
#include <exception>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <pluginlib/exceptions.hpp>
#include <mapviz/read_setting.hpp>

namespace mapviz
{
namespace
{
/// Reads one entry of the "displays" list, filling in defaults for anything
/// missing or unreadable.  Throws if the entry has no type.
DisplaySpec ReadDisplay(const YAML::Node & entry, const ReportSettingFunction & report)
{
  if (!entry.IsMap() || !entry["type"]) {
    throw std::invalid_argument("it has no type");
  }

  DisplaySpec display;
  display.type = entry["type"].as<std::string>();
  display.name = ReadSetting<std::string>(entry, "name", report).value_or(display.type);
  display.config = YAML::Node(YAML::NodeType::Map);
  if (const YAML::Node config = entry["config"]; config && config.IsMap()) {
    display.config = config;
  } else if (config && !config.IsNull()) {
    report("config", "not a map of settings");
  }
  display.visible =
    ReadSetting<bool>(display.config, "visible", report).value_or(display.visible);
  display.collapsed =
    ReadSetting<bool>(display.config, "collapsed", report).value_or(display.collapsed);
  return display;
}
}  // namespace

std::optional<std::string> TryLoadDisplay(const std::function<void()> & load)
{
  try {
    load();
    return std::nullopt;
  } catch (const pluginlib::PluginlibException & e) {
    return std::string("could not be created: ") + e.what();
  } catch (const UnreadableSettings & e) {
    return std::string("was loaded without settings that can't be read: ") + e.what();
  } catch (const YAML::Exception & e) {
    return std::string("failed with a YAML error: ") + e.what();
  } catch (const rclcpp::exceptions::RCLError & e) {
    return std::string("failed with an RCL error: ") + e.what();
  } catch (const std::exception & e) {
    return std::string("failed: ") + e.what();
  } catch (...) {
    return std::string("failed with an unknown error");
  }
}

bool IsRequestedDisplay(
  const std::string & name,
  const std::string & type,
  const std::string & wanted_name,
  const std::string & wanted_type)
{
  return name == wanted_name && (wanted_type.empty() || type == wanted_type);
}

std::vector<std::string> LoadDisplays(
  const YAML::Node & displays,
  const LoadDisplayFunction & load_display,
  const rclcpp::Logger & logger)
{
  std::vector<std::string> failures;
  if (!displays.IsSequence()) {
    RCLCPP_ERROR(logger, "The config's displays are not a list; no displays were loaded.");
    failures.emplace_back("displays (not a list)");
    return failures;
  }

  for (size_t i = 0; i < displays.size(); i++) {
    // Until the entry has been read, all there is to identify it by is its
    // position in the list.
    std::string label = "display " + std::to_string(i + 1);
    std::vector<std::string> ignored;
    const auto report = [&ignored](const std::string & key, const std::string & reason) {
        ignored.push_back(key + " (" + reason + ")");
      };
    const std::optional<std::string> failure = TryLoadDisplay(
      [&]() {
        const DisplaySpec display = ReadDisplay(displays[i], report);
        label = display.type + " (" + display.name + ")";
        load_display(display);
      });
    for (const std::string & setting : ignored) {
      RCLCPP_ERROR(logger, "Ignoring a setting of %s: %s", label.c_str(), setting.c_str());
    }
    if (failure) {
      RCLCPP_ERROR(logger, "%s %s", label.c_str(), failure->c_str());
    }
    if (failure || !ignored.empty()) {
      failures.push_back(label);
    }
  }
  return failures;
}

std::optional<YAML::Node> LoadConfigFile(
  const std::string & filename,
  const rclcpp::Logger & logger)
{
  YAML::Node config;
  try {
    config = YAML::LoadFile(filename);
  } catch (const YAML::BadFile &) {
    RCLCPP_WARN(logger, "Could not open the config file %s", filename.c_str());
    return std::nullopt;
  } catch (const YAML::Exception & e) {
    RCLCPP_ERROR(logger, "Could not read the config file %s: %s", filename.c_str(), e.what());
    return std::nullopt;
  }

  if (config.IsNull()) {
    return YAML::Node(YAML::NodeType::Map);
  }
  if (!config.IsMap()) {
    RCLCPP_ERROR(logger, "The config file %s does not hold a map of settings", filename.c_str());
    return std::nullopt;
  }
  return config;
}

bool SaveConfigFile(
  const std::string & filename,
  const std::string & config,
  const rclcpp::Logger & logger)
{
  QSaveFile file(QString::fromStdString(filename));
  // A file that can be written in a folder that can't has to be written in
  // place.
  file.setDirectWriteFallback(true);
  const auto size = static_cast<qint64>(config.size());
  if (
    !file.open(QIODevice::WriteOnly) || file.write(config.data(), size) != size ||
    !file.commit())
  {
    RCLCPP_ERROR(
      logger, "Could not save the config file %s: %s", filename.c_str(),
      file.errorString().toStdString().c_str());
    return false;
  }
  return true;
}

DisplaySpec CopyDisplay(
  const DisplaySpec & display,
  const SaveDisplayConfigFunction & save_config)
{
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "type" << YAML::Value << display.type;
  out << YAML::Key << "name" << YAML::Value << display.name;
  out << YAML::Key << "config" << YAML::Value;
  out << YAML::BeginMap;
  out << YAML::Key << "visible" << YAML::Value << display.visible;
  out << YAML::Key << "collapsed" << YAML::Value << display.collapsed;
  save_config(out);
  out << YAML::EndMap;
  out << YAML::EndMap;
  if (!out.good()) {
    throw YAML::EmitterException(out.GetLastError());
  }

  // YAML::Load() parses the text; constructing a YAML::Node from it would
  // instead make a single scalar holding the whole document.
  return ReadDisplay(
    YAML::Load(out.c_str()),
    [](const std::string & key, const std::string & reason) {
      throw UnreadableSettings(key + " (" + reason + ")");
    });
}
QMessageBox * ShowLoadFailures(QWidget * parent, const std::vector<std::string> & failures)
{
  std::string message = "The following display(s) could not be loaded, or lost some settings:\n";
  for (const std::string & failure : failures) {
    message += failure + "\n";
  }
  message += "\nCheck the ROS log for more details.";

  auto * box = new QMessageBox(
    QMessageBox::Warning, "Failed to load displays", QString::fromStdString(message),
    QMessageBox::Ok, parent);
  box->setAttribute(Qt::WA_DeleteOnClose);
  box->open();
  return box;
}

}  // namespace mapviz
