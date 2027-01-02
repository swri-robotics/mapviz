// *****************************************************************************
//
// Copyright (c) 2027, Southwest Research Institute® (SwRI®)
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

// Displays for test_main_window.cpp to add.  The mapviz package has none of its
// own, and the ones in mapviz_plugins are built after it.

#include <QLineEdit>
#include <QPointer>
#include <QString>
#include <QStringAlgorithms>
#include <QVBoxLayout>
#include <QWidget>

#include <yaml-cpp/yaml.h>

#include <functional>
#include <iterator>
#include <stdexcept>
#include <string>
#include <utility>

#include <mapviz/mapviz_plugin.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mapviz_test_displays
{
/// A display with one setting, which is the text in its form.
class Note : public mapviz::MapvizPlugin
{
public:
  /// @param[in] setting What the text is called in a config.
  explicit Note(std::string setting = "text")
  : setting_(std::move(setting)), form_(new QWidget()), text_(new QLineEdit(form_))
  {
    text_->setObjectName("text");
    auto * layout = new QVBoxLayout(form_);
    layout->addWidget(text_);
  }

  ~Note() override
  {
    // Otherwise the window's list of displays owns it.
    if (form_ && form_->parentWidget() == nullptr) {
      delete form_;
    }
  }

  bool Initialize(QOpenGLWidget *) override
  {
    initialized_ = true;
    return true;
  }
  void Shutdown() override {}
  void ClearHistory() override
  {
    if (text_) {
      text_->clear();
    }
  }
  QWidget * GetConfigWidget(QWidget *) override {return form_;}
  void PrintError(const std::string &) override {}
  void PrintInfo(const std::string &) override {}
  void PrintWarning(const std::string &) override {}

protected:
  void Draw(double, double, double) override {}
  void Transform() override {}
  void LoadConfig(const YAML::Node & node, const std::string &) override
  {
    if (node[setting_]) {
      text_->setText(QString::fromStdString(node[setting_].as<std::string>()));
    }
  }
  void SaveConfig(YAML::Emitter & emitter, const std::string &) override
  {
    if (text_->text() == "unsavable") {
      throw std::runtime_error("This text can't be saved");
    }
    emitter << YAML::Key << setting_ << YAML::Value << text_->text().toStdString();
  }

private:
  const std::string setting_;
  QPointer<QWidget> form_;
  QPointer<QLineEdit> text_;
};

/// Another type, to tell whether a display's type is kept.
class Label : public Note {};

/// Stands in for the displays that the Auto button adds.  Its text is the topic,
/// and it also keeps the QoS that it is given.
class Topic : public Note
{
public:
  Topic()
  : Note("topic") {}

protected:
  void LoadConfig(const YAML::Node & node, const std::string & path) override
  {
    Note::LoadConfig(node, path);
    reliability_ = node["qos_reliability"].as<int>(-1);
    durability_ = node["qos_durability"].as<int>(-1);
    if (node["topic"].as<std::string>("").find("unloadable") != std::string::npos) {
      throw std::runtime_error("This topic can't be loaded");
    }
  }
  void SaveConfig(YAML::Emitter & emitter, const std::string & path) override
  {
    Note::SaveConfig(emitter, path);
    emitter << YAML::Key << "qos_reliability" << YAML::Value << reliability_;
    emitter << YAML::Key << "qos_durability" << YAML::Value << durability_;
  }

private:
  int reliability_ = -1;
  int durability_ = -1;
};

/// Stands in for the Tile Map display.  Its text is the source.
class Map : public Note
{
public:
  Map()
  : Note("source") {}
};

/// A display that can't be created.
class Broken : public Note
{
public:
  Broken() {throw std::runtime_error("This display is broken");}
};
}  // namespace mapviz_test_displays

PLUGINLIB_EXPORT_CLASS(mapviz_test_displays::Note, mapviz::MapvizPlugin)
PLUGINLIB_EXPORT_CLASS(mapviz_test_displays::Label, mapviz::MapvizPlugin)
PLUGINLIB_EXPORT_CLASS(mapviz_test_displays::Topic, mapviz::MapvizPlugin)
PLUGINLIB_EXPORT_CLASS(mapviz_test_displays::Map, mapviz::MapvizPlugin)
PLUGINLIB_EXPORT_CLASS(mapviz_test_displays::Broken, mapviz::MapvizPlugin)
