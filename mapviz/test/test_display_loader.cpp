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
#include <sys/resource.h>
#include <yaml-cpp/yaml.h>

#include <csignal>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include <mapviz/display_loader.hpp>
#include <mapviz/read_setting.hpp>
#include <pluginlib/exceptions.hpp>
#include <rclcpp/rclcpp.hpp>

using mapviz::CopyDisplay;
using mapviz::DisplaySpec;
using mapviz::IsRequestedDisplay;
using mapviz::LoadConfigFile;
using mapviz::LoadDisplays;
using mapviz::ReadSetting;
using mapviz::SaveConfigFile;
using mapviz::TryLoadDisplay;

namespace
{
const rclcpp::Logger kLogger = rclcpp::get_logger("test_display_loader");

void LoadsFine(const DisplaySpec &) {}

/// Loads @p yaml's displays, recording the ones that loaded and letting
/// @p fail throw for any display it chooses.
struct Load
{
  explicit Load(
    const std::string & yaml,
    std::function<void(const DisplaySpec &)> fail = LoadsFine)
  {
    failures = LoadDisplays(
      YAML::Load(yaml)["displays"],
      [this, &fail](const DisplaySpec & display) {
        fail(display);
        loaded.push_back(display);
      },
      kLogger);
  }

  std::vector<std::string> Names() const
  {
    std::vector<std::string> names;
    for (const DisplaySpec & display : loaded) {
      names.push_back(display.name);
    }
    return names;
  }

  std::vector<DisplaySpec> loaded;
  std::vector<std::string> failures;
};

const char kThreeDisplays[] =
  "displays:\n"
  "  - type: mapviz_plugins/grid\n"
  "    name: first\n"
  "    config: {visible: true, collapsed: false}\n"
  "  - type: mapviz_plugins/odometry\n"
  "    name: second\n"
  "    config: {visible: false, collapsed: true, topic: /odom}\n"
  "  - type: mapviz_plugins/pose\n"
  "    name: third\n"
  "    config: {visible: true, collapsed: true}\n";

const std::vector<std::string> kFirstAndThird = {"first", "third"};

/// A failure a display can hit while being created or configured.
struct FailureCase
{
  std::string name;
  std::function<void()> fail;
};

void PrintTo(const FailureCase & failure_case, std::ostream * os)
{
  *os << failure_case.name;
}

[[noreturn]] void ThrowLibraryLoadError()
{
  throw pluginlib::LibraryLoadException("no such plugin");
}

void ThrowYamlError()
{
  YAML::Node config = YAML::Load("{topic: /odom}");
  config["topic"].as<int>();
}

[[noreturn]] void ThrowRclError()
{
  rcl_error_state_t state{};
  std::snprintf(state.message, sizeof(state.message), "%s", "simulated failure");
  throw rclcpp::exceptions::RCLError(RCL_RET_ERROR, &state, "loading a display");
}

[[noreturn]] void ThrowInvalidTopicName()
{
  throw rclcpp::exceptions::InvalidTopicNameError("not a topic", "has a space", 3);
}

[[noreturn]] void ThrowNonStandardException()
{
  throw 42;
}
}  // namespace

TEST(DisplayLoader, LoadsEveryDisplay)
{
  const Load load(kThreeDisplays);

  EXPECT_TRUE(load.failures.empty());
  ASSERT_EQ(3u, load.loaded.size());
  EXPECT_EQ("mapviz_plugins/odometry", load.loaded[1].type);
  EXPECT_EQ("second", load.loaded[1].name);
  EXPECT_FALSE(load.loaded[1].visible);
  EXPECT_TRUE(load.loaded[1].collapsed);
  EXPECT_EQ("/odom", load.loaded[1].config["topic"].as<std::string>());
}

class DisplayLoaderFailure : public ::testing::TestWithParam<FailureCase> {};

TEST_P(DisplayLoaderFailure, KeepsLoadingTheOtherDisplays)
{
  // Any one display failing, however it fails, must not stop the displays
  // after it from loading (#835).
  const Load load(
    kThreeDisplays, [](const DisplaySpec & display) {
      if (display.name == "second") {
        GetParam().fail();
      }
    });

  EXPECT_EQ(kFirstAndThird, load.Names());
  ASSERT_EQ(1u, load.failures.size());
  EXPECT_EQ("mapviz_plugins/odometry (second)", load.failures[0]);
}

/// Every way a display can fail while being created or configured.
std::vector<FailureCase> Failures()
{
  return {
    FailureCase{"missing_library", ThrowLibraryLoadError},
    FailureCase{"yaml_error", ThrowYamlError},
    // Used to be logged but left out of the "failed to load" dialog.
    FailureCase{"rcl_error", ThrowRclError},
    // An invalid topic name, which is not an RCLError, used to escape
    // Mapviz::Open() and skip every display after it.
    FailureCase{"invalid_topic_name", ThrowInvalidTopicName},
    FailureCase{"not_a_std_exception", ThrowNonStandardException}};
}

INSTANTIATE_TEST_SUITE_P(
  Failures, DisplayLoaderFailure,
  ::testing::ValuesIn(Failures()),
  [](const ::testing::TestParamInfo<FailureCase> & info) {return info.param.name;});

class TryLoadDisplayFailure : public ::testing::TestWithParam<FailureCase> {};

TEST_P(TryLoadDisplayFailure, DescribesTheFailureInsteadOfThrowing)
{
  // The add_mapviz_display service loads displays on the GUI thread, where
  // anything thrown ends the event loop.
  std::optional<std::string> failure;
  EXPECT_NO_THROW(failure = TryLoadDisplay(GetParam().fail));
  ASSERT_TRUE(failure);
  EXPECT_FALSE(failure->empty());
}

INSTANTIATE_TEST_SUITE_P(
  Failures, TryLoadDisplayFailure,
  ::testing::ValuesIn(Failures()),
  [](const ::testing::TestParamInfo<FailureCase> & info) {return info.param.name;});

TEST(TryLoadDisplay, ReportsNothingWhenTheDisplayLoads)
{
  bool loaded = false;
  EXPECT_FALSE(TryLoadDisplay([&loaded]() {loaded = true;}));
  EXPECT_TRUE(loaded);
}

TEST(TryLoadDisplay, NamesTheSettingsADisplayWasLoadedWithout)
{
  const std::optional<std::string> failure = TryLoadDisplay(
    []() {throw mapviz::UnreadableSettings("size (bad conversion)");});

  ASSERT_TRUE(failure);
  EXPECT_EQ(
    "was loaded without settings that can't be read: size (bad conversion)", *failure);
}

TEST(TryLoadDisplay, ReportsAServicePropertyOfTheWrongType)
{
  // add_mapviz_display passes every property as a string, so a word where a
  // plugin reads a number throws from the plugin's LoadConfig(), and used to
  // crash mapviz.
  YAML::Node config;
  config["max_speed"] = std::string("fast");

  const std::optional<std::string> failure = TryLoadDisplay(
    [&config]() {config["max_speed"].as<double>();});

  ASSERT_TRUE(failure);
  EXPECT_EQ(0u, failure->rfind("failed with a YAML error: ", 0)) << *failure;
}

TEST(IsRequestedDisplay, MatchesTheNameAndType)
{
  EXPECT_TRUE(IsRequestedDisplay("gps", "mapviz_plugins/gps", "gps", "mapviz_plugins/gps"));
  EXPECT_FALSE(IsRequestedDisplay("gps", "mapviz_plugins/gps", "GPS", "mapviz_plugins/gps"));
  EXPECT_FALSE(IsRequestedDisplay("gps", "mapviz_plugins/gps", "gps", "mapviz_plugins/odometry"));
}

TEST(IsRequestedDisplay, MatchesAnyTypeWhenTheRequestNamesNone)
{
  EXPECT_TRUE(IsRequestedDisplay("gps", "mapviz_plugins/gps", "gps", ""));
  EXPECT_FALSE(IsRequestedDisplay("gps", "mapviz_plugins/gps", "", ""));
}

TEST(DisplayLoader, FillsInMissingSettings)
{
  // Missing settings used to throw before the display was even tried, and
  // that stopped the whole config from loading.
  const Load load(
    "displays:\n"
    "  - type: mapviz_plugins/grid\n");

  EXPECT_TRUE(load.failures.empty());
  ASSERT_EQ(1u, load.loaded.size());
  EXPECT_EQ("mapviz_plugins/grid", load.loaded[0].name);
  EXPECT_TRUE(load.loaded[0].visible);
  EXPECT_FALSE(load.loaded[0].collapsed);
  EXPECT_TRUE(load.loaded[0].config.IsMap());
}

TEST(DisplayLoader, ReportsADisplayWithoutAType)
{
  const Load load(
    "displays:\n"
    "  - name: nameless\n"
    "  - type: mapviz_plugins/grid\n"
    "    name: grid\n");

  EXPECT_EQ(std::vector<std::string>{"grid"}, load.Names());
  EXPECT_EQ(std::vector<std::string>{"display 1"}, load.failures);
}

TEST(DisplayLoader, LoadsADisplayWithoutItsUnreadableSettings)
{
  // One bad value used to keep the display from loading at all (see #1182).
  const Load load(
    "displays:\n"
    "  - type: mapviz_plugins/grid\n"
    "    name: grid\n"
    "  - type: mapviz_plugins/pose\n"
    "    name: pose\n"
    "    config: {visible: sometimes, collapsed: true, topic: /pose}\n"
    "  - type: mapviz_plugins/path\n"
    "    name: path\n"
    "    config: {visible: false, collapsed: [1]}\n"
    "  - type: mapviz_plugins/route\n"
    "    name: {first: route}\n");

  EXPECT_EQ(
    (std::vector<std::string>{"grid", "pose", "path", "mapviz_plugins/route"}), load.Names());
  ASSERT_EQ(4u, load.loaded.size());
  EXPECT_TRUE(load.loaded[1].visible);
  EXPECT_TRUE(load.loaded[1].collapsed);
  EXPECT_EQ("/pose", load.loaded[1].config["topic"].as<std::string>());
  EXPECT_FALSE(load.loaded[2].visible);
  EXPECT_FALSE(load.loaded[2].collapsed);

  EXPECT_EQ(
    (std::vector<std::string>{
    "mapviz_plugins/pose (pose)", "mapviz_plugins/path (path)",
    "mapviz_plugins/route (mapviz_plugins/route)"}),
    load.failures);
}

TEST(DisplayLoader, LoadsADisplayWhoseConfigIsNotAMap)
{
  const Load load(
    "displays:\n"
    "  - {type: mapviz_plugins/grid, name: grid, config: none}\n"
    "  - {type: mapviz_plugins/path, name: path, config: }\n");

  ASSERT_EQ(2u, load.loaded.size());
  EXPECT_TRUE(load.loaded[0].config.IsMap());
  EXPECT_TRUE(load.loaded[1].config.IsMap());
  // An empty config is what a display with no settings has.
  EXPECT_EQ(std::vector<std::string>{"mapviz_plugins/grid (grid)"}, load.failures);
}

TEST(DisplayLoader, ReportsDisplaysThatAreNotAList)
{
  const Load load("displays: mapviz_plugins/grid\n");

  EXPECT_TRUE(load.loaded.empty());
  EXPECT_EQ(1u, load.failures.size());
}

TEST(DisplayLoader, LoadsNothingFromAnEmptyList)
{
  const Load load("displays: []\n");

  EXPECT_TRUE(load.loaded.empty());
  EXPECT_TRUE(load.failures.empty());
}

/// A config file that is removed again when the test ends.
class ConfigFile
{
public:
  explicit ConfigFile(const std::string & contents)
  : path_(::testing::TempDir() + "test_display_loader.mvc")
  {
    std::ofstream(path_) << contents;
  }

  ~ConfigFile() {std::remove(path_.c_str());}

  const std::string & Path() const {return path_;}

private:
  std::string path_;
};

TEST(ConfigFile, ReadsAConfig)
{
  const ConfigFile file("fixed_frame: map\ndisplays: []\n");

  const std::optional<YAML::Node> config = LoadConfigFile(file.Path(), kLogger);

  ASSERT_TRUE(config);
  EXPECT_EQ("map", (*config)["fixed_frame"].as<std::string>());
}

TEST(ConfigFile, ReadsAnEmptyFileAsAnEmptyConfig)
{
  const ConfigFile file("");

  const std::optional<YAML::Node> config = LoadConfigFile(file.Path(), kLogger);

  ASSERT_TRUE(config);
  EXPECT_TRUE(config->IsMap());
  EXPECT_EQ(0u, config->size());
}

TEST(ConfigFile, ReportsAMissingFile)
{
  // Mapviz opens ~/.mapviz_config at startup, which the first run doesn't
  // have yet.  Throwing from there used to skip the rest of startup.
  EXPECT_FALSE(LoadConfigFile(::testing::TempDir() + "no_such_config.mvc", kLogger));
}

TEST(ConfigFile, ReportsInvalidYaml)
{
  const ConfigFile file("displays:\n  - type: mapviz_plugins/grid\n    name: [unclosed\n");

  EXPECT_FALSE(LoadConfigFile(file.Path(), kLogger));
}

TEST(ConfigFile, ReportsAFileThatIsNotAMapOfSettings)
{
  const ConfigFile file("- mapviz_plugins/grid\n- mapviz_plugins/path\n");

  EXPECT_FALSE(LoadConfigFile(file.Path(), kLogger));
}

std::string Contents(const std::string & path)
{
  std::ifstream file(path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

TEST(ConfigFile, SavesOverAnOlderConfig)
{
  const ConfigFile file("fixed_frame: odom\ntarget_frame: base_link\n");

  EXPECT_TRUE(SaveConfigFile(file.Path(), "fixed_frame: map", kLogger));
  EXPECT_EQ("fixed_frame: map", Contents(file.Path()));
}

TEST(ConfigFile, ReportsAFolderThatIsNotThere)
{
  EXPECT_FALSE(
    SaveConfigFile(::testing::TempDir() + "no_such_folder/config.mvc", "a: b", kLogger));
}

TEST(ConfigFile, KeepsTheOldConfigWhenTheNewOneDoesNotFit)
{
  // Saving to a full disk used to leave the start of the new config, or
  // nothing, in place of the old one.  A limit on the size of files makes
  // writing fail the same way.
  const ConfigFile file("fixed_frame: odom\n");
  rlimit limit{};
  ASSERT_EQ(0, getrlimit(RLIMIT_FSIZE, &limit));
  const rlimit small{100, limit.rlim_max};
  auto * const handler = std::signal(SIGXFSZ, SIG_IGN);
  ASSERT_EQ(0, setrlimit(RLIMIT_FSIZE, &small));
  const bool saved =
    SaveConfigFile(file.Path(), "fixed_frame: " + std::string(100000, 'x'), kLogger);
  setrlimit(RLIMIT_FSIZE, &limit);
  std::signal(SIGXFSZ, handler);

  EXPECT_FALSE(saved);
  EXPECT_EQ("fixed_frame: odom\n", Contents(file.Path()));
}

DisplaySpec OdometryDisplay()
{
  DisplaySpec display;
  display.type = "mapviz_plugins/odometry";
  display.name = "wheel odometry";
  display.visible = false;
  display.collapsed = true;
  return display;
}

TEST(CopyDisplay, KeepsThePluginsSettings)
{
  // Duplicating a display used to throw YAML::BadSubscript, which crashed
  // mapviz (#1001): the settings were never parsed back into a map.
  const DisplaySpec copy = CopyDisplay(
    OdometryDisplay(), [](YAML::Emitter & out) {
      out << YAML::Key << "topic" << YAML::Value << "/odom";
      out << YAML::Key << "buffer_size" << YAML::Value << 250;
      out << YAML::Key << "arrow_size" << YAML::Value << 12.5;
      out << YAML::Key << "qos" << YAML::Value << YAML::BeginMap;
      out << YAML::Key << "depth" << YAML::Value << 10;
      out << YAML::EndMap;
      out << YAML::Key << "frames" << YAML::Value << YAML::Flow << YAML::BeginSeq;
      out << "map" << "odom";
      out << YAML::EndSeq;
    });

  ASSERT_TRUE(copy.config.IsMap());
  EXPECT_EQ("/odom", copy.config["topic"].as<std::string>());
  EXPECT_EQ(250, copy.config["buffer_size"].as<int>());
  EXPECT_DOUBLE_EQ(12.5, copy.config["arrow_size"].as<double>());
  EXPECT_EQ(10, copy.config["qos"]["depth"].as<int>());
  EXPECT_EQ(
    (std::vector<std::string>{"map", "odom"}),
    copy.config["frames"].as<std::vector<std::string>>());
}

TEST(CopyDisplay, KeepsTheDisplaysTypeNameAndState)
{
  const DisplaySpec copy = CopyDisplay(OdometryDisplay(), [](YAML::Emitter &) {});

  EXPECT_EQ("mapviz_plugins/odometry", copy.type);
  EXPECT_EQ("wheel odometry", copy.name);
  EXPECT_FALSE(copy.visible);
  EXPECT_TRUE(copy.collapsed);
  // The plugin reads these from its config, as it does when loaded from a file.
  ASSERT_TRUE(copy.config.IsMap());
  EXPECT_FALSE(copy.config["visible"].as<bool>());
  EXPECT_TRUE(copy.config["collapsed"].as<bool>());
}

TEST(CopyDisplay, KeepsStringsThatLookLikeYaml)
{
  const std::vector<std::string> values = {
    "a: b", "- item", "{x: 1}", "#ff0000", "'quoted'", "two\nlines", "", "true"};

  DisplaySpec display = OdometryDisplay();
  display.name = "name: with a colon";
  const DisplaySpec copy = CopyDisplay(
    display, [&values](YAML::Emitter & out) {
      for (size_t i = 0; i < values.size(); i++) {
        out << YAML::Key << "value" + std::to_string(i) << YAML::Value << values[i];
      }
    });

  EXPECT_EQ("name: with a colon", copy.name);
  for (size_t i = 0; i < values.size(); i++) {
    EXPECT_EQ(values[i], copy.config["value" + std::to_string(i)].as<std::string>());
  }
}

TEST(CopyDisplay, ReportsSettingsThatCannotBeWritten)
{
  // A sequence left open makes the emitter reject the end of the config map.
  EXPECT_THROW(
    CopyDisplay(OdometryDisplay(), [](YAML::Emitter & out) {out << YAML::BeginSeq;}),
    YAML::Exception);
}

TEST(ReadSetting, ReadsASetting)
{
  const YAML::Node config = YAML::Load("view_scale: 0.15\nfixed_frame: map\nrotate_90: true\n");
  EXPECT_EQ(std::optional<float>(0.15f), ReadSetting<float>(config, "view_scale", kLogger));
  EXPECT_EQ(
    std::optional<std::string>("map"), ReadSetting<std::string>(config, "fixed_frame", kLogger));
  EXPECT_EQ(std::optional<bool>(true), ReadSetting<bool>(config, "rotate_90", kLogger));
}

TEST(ReadSetting, GivesNothingForAMissingSetting)
{
  const YAML::Node config = YAML::Load("fixed_frame: map\n");
  EXPECT_FALSE(ReadSetting<float>(config, "view_scale", kLogger));
}

TEST(ReadSetting, GivesNothingForASettingThatCannotBeRead)
{
  // A view scale too big for a float, or a NaN written the way YAML doesn't
  // spell it, made the whole config stop loading at that setting, displays
  // and all.
  const YAML::Node config = YAML::Load(
    "big: 1e300\nnan: nan\nword: wide\nmaybe: perhaps\nlist: [1, 2]\n");
  EXPECT_FALSE(ReadSetting<float>(config, "big", kLogger));
  EXPECT_FALSE(ReadSetting<float>(config, "nan", kLogger));
  EXPECT_FALSE(ReadSetting<int>(config, "word", kLogger));
  EXPECT_FALSE(ReadSetting<bool>(config, "maybe", kLogger));
  EXPECT_FALSE(ReadSetting<double>(config, "list", kLogger));
  // A double holds what a float can't.
  EXPECT_EQ(std::optional<double>(1e300), ReadSetting<double>(config, "big", kLogger));
}
