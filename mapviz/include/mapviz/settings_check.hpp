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


#ifndef MAPVIZ__SETTINGS_CHECK_HPP_
#define MAPVIZ__SETTINGS_CHECK_HPP_

#include <QAbstractButton>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QColor>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QList>
#include <QRadioButton>
#include <QSlider>
#include <QSpinBox>
#include <QString>
#include <QStringList>
#include <QWidget>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mapviz/color_button.hpp>
#include <mapviz/mapviz_plugin.hpp>

/**
 * @file
 * For tests: checks that a display saves and loads the settings in its panel.
 *
 * The check finds the controls in the panel by itself, so it also covers a
 * setting that is added later.  Use it in a test of any display:
 *
 *   const mapviz::SettingsCheck check = mapviz::CheckSettings(create);
 *   EXPECT_GT(check.settings, 0);
 *   for (const std::string & problem : check.problems) {
 *     ADD_FAILURE() << problem;
 *   }
 *
 * It can't find what has no control in the panel, such as a place that is
 * dragged on the map, or a topic's QoS.
 */
namespace mapviz
{
/// What CheckSettings() found.
struct SettingsCheck
{
  /// How many controls it was able to change.
  int settings = 0;
  /// A description of each setting that didn't come back.
  std::vector<std::string> problems;
};

namespace settings_check
{
/// The controls in a display's panel that hold a setting, always in the same
/// order.  Push buttons do something instead, other than those for colors.
inline QList<QWidget *> Controls(MapvizPlugin & plugin, const QStringList & ignored)
{
  QList<QWidget *> controls;
  QWidget * panel = plugin.GetConfigWidget(nullptr);
  if (panel == nullptr) {
    return controls;
  }
  for (QWidget * widget : panel->findChildren<QWidget *>()) {
    // Spin boxes and combo boxes have a text field of their own.
    const bool is_part = qobject_cast<QAbstractSpinBox *>(widget->parentWidget()) != nullptr ||
      qobject_cast<QComboBox *>(widget->parentWidget()) != nullptr;
    const auto * text = qobject_cast<QLineEdit *>(widget);
    const bool is_setting = (text != nullptr && !text->isReadOnly()) ||
      qobject_cast<QCheckBox *>(widget) != nullptr ||
      qobject_cast<QRadioButton *>(widget) != nullptr ||
      qobject_cast<QComboBox *>(widget) != nullptr ||
      qobject_cast<QSpinBox *>(widget) != nullptr ||
      qobject_cast<QDoubleSpinBox *>(widget) != nullptr ||
      qobject_cast<QSlider *>(widget) != nullptr ||
      qobject_cast<ColorButton *>(widget) != nullptr;
    if (is_setting && !is_part && !ignored.contains(widget->objectName())) {
      controls.append(widget);
    }
  }
  return controls;
}

/// What a control shows.
inline QString Shown(const QWidget * control)
{
  if (const auto * text = qobject_cast<const QLineEdit *>(control)) {
    return text->text();
  }
  if (const auto * button = qobject_cast<const ColorButton *>(control)) {
    return button->color().name();
  }
  if (const auto * button = qobject_cast<const QAbstractButton *>(control)) {
    return button->isChecked() ? "checked" : "unchecked";
  }
  if (const auto * list = qobject_cast<const QComboBox *>(control)) {
    return list->currentText();
  }
  // Not their text, which can be empty until they are on the screen.
  if (const auto * number = qobject_cast<const QSpinBox *>(control)) {
    return QString::number(number->value());
  }
  if (const auto * decimal = qobject_cast<const QDoubleSpinBox *>(control)) {
    return QString::number(decimal->value(), 'f', decimal->decimals());
  }
  if (const auto * slider = qobject_cast<const QSlider *>(control)) {
    return QString::number(slider->value());
  }
  return "";
}

/// A way to change a control, like a user does.
using Change = std::function<void (QWidget *)>;

template<typename SpinBoxT>
std::vector<Change> NumberChanges(const SpinBoxT * number, double step)
{
  std::vector<Change> changes;
  // The last one is used when every control is changed at once.
  const double near = number->value() + step <= number->maximum() ?
    number->value() + step : number->value() - step;
  for (const double value : {
        static_cast<double>(number->minimum()), static_cast<double>(number->maximum()), near})
  {
    changes.emplace_back(
      [value](QWidget * control) {
        auto * box = qobject_cast<SpinBoxT *>(control);
        box->setValue(static_cast<decltype(box->value())>(value));
        box->editingFinished();
      });
  }
  return changes;
}

/// Every choice for a control with few of them, and otherwise the ones that
/// are most likely to get lost.
inline std::vector<Change> Changes(const QWidget * control)
{
  std::vector<Change> changes;
  if (const auto * text = qobject_cast<const QLineEdit *>(control)) {
    // Empty is a value too, and the others need quotes in a config.
    for (const QString & value : {
          QString(), QString("it's #1: \"5\""), QString("null"), QString("/settings/check")})
    {
      if (value != text->text()) {
        changes.emplace_back(
          [value](QWidget * changed) {
            auto * edit = qobject_cast<QLineEdit *>(changed);
            edit->setText(value);
            edit->textEdited(value);
            edit->editingFinished();
          });
      }
    }
  } else if (qobject_cast<const ColorButton *>(control) != nullptr) {
    changes.emplace_back(
      [](QWidget * changed) {
        auto * button = qobject_cast<ColorButton *>(changed);
        button->setColor(QColor("#12ab9f"));
        button->colorEdited(button->color());
      });
  } else if (const auto * button = qobject_cast<const QAbstractButton *>(control)) {
    // Clicking a selected radio button doesn't change it.
    if (!button->isChecked() || qobject_cast<const QCheckBox *>(button) != nullptr) {
      changes.emplace_back(
        [](QWidget * changed) {qobject_cast<QAbstractButton *>(changed)->click();});
    }
  } else if (const auto * list = qobject_cast<const QComboBox *>(control)) {
    for (int i = 0; i < list->count(); i++) {
      if (i != list->currentIndex()) {
        changes.emplace_back(
          [i](QWidget * changed) {
            auto * box = qobject_cast<QComboBox *>(changed);
            box->setCurrentIndex(i);
            box->activated(i);
            box->textActivated(box->currentText());
          });
      }
    }
  } else if (const auto * number = qobject_cast<const QSpinBox *>(control)) {
    changes = NumberChanges(number, 1.0);
  } else if (const auto * decimal = qobject_cast<const QDoubleSpinBox *>(control)) {
    // One more in the last place, which is the first to be rounded off.
    changes = NumberChanges(decimal, std::pow(10.0, -decimal->decimals()));
  } else if (const auto * slider = qobject_cast<const QSlider *>(control)) {
    for (const int value : {slider->minimum(), slider->maximum(), slider->value() + 1}) {
      changes.emplace_back(
        [value](QWidget * changed) {qobject_cast<QSlider *>(changed)->setValue(value);});
    }
  }
  return changes;
}

inline std::string Save(MapvizPlugin & plugin, const std::string & directory)
{
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, directory);
  emitter << YAML::EndMap;
  return emitter.c_str();
}
}  // namespace settings_check

/**
 * Changes each control in a display's panel, and then all of them together.
 * After each change, it saves the display, loads that into a new one, and
 * compares every control, and what the new one saves.
 *
 * Needs a QApplication.
 *
 * @param create   makes a display that is ready to load a config
 * @param ignored  the object names of controls that aren't settings
 */
inline SettingsCheck CheckSettings(
  const std::function<std::shared_ptr<MapvizPlugin>()> & create,
  const QStringList & ignored = {})
{
  // Where the config would be: displays can save paths relative to it.
  const std::string directory = "/settings/config";
  SettingsCheck result;

  const auto check = [&](const std::string & change, MapvizPlugin & plugin) {
      const std::string saved = settings_check::Save(plugin, directory);
      const std::shared_ptr<MapvizPlugin> loaded = create();
      try {
        loaded->LoadConfigPlugin(YAML::Load(saved), directory);
      } catch (const std::exception & e) {
        result.problems.push_back(change + " saves a config that can't be loaded: " + e.what());
        return;
      }

      const QList<QWidget *> before = settings_check::Controls(plugin, ignored);
      const QList<QWidget *> after = settings_check::Controls(*loaded, ignored);
      for (int i = 0; i < std::min(before.size(), after.size()); i++) {
        const QString expected = settings_check::Shown(before[i]);
        const QString actual = settings_check::Shown(after[i]);
        if (expected != actual) {
          result.problems.push_back(
            change + " loses \"" + before[i]->objectName().toStdString() + "\": it was \"" +
            expected.toStdString() + "\", and is \"" + actual.toStdString() + "\" when loaded");
        }
      }
      const std::string saved_again = settings_check::Save(*loaded, directory);
      if (saved != saved_again) {
        result.problems.push_back(
          change + " saves something else once it is loaded:\n" + saved + "\nand then:\n" +
          saved_again);
      }
    };

  const std::shared_ptr<MapvizPlugin> original = create();
  check("Changing nothing", *original);

  const QList<QWidget *> controls = settings_check::Controls(*original, ignored);
  const std::shared_ptr<MapvizPlugin> all_changed = create();
  for (int i = 0; i < controls.size(); i++) {
    const std::vector<settings_check::Change> changes = settings_check::Changes(controls[i]);
    bool changed = false;
    for (const settings_check::Change & change : changes) {
      const std::shared_ptr<MapvizPlugin> plugin = create();
      QWidget * control = settings_check::Controls(*plugin, ignored)[i];
      change(control);
      const QString shown = settings_check::Shown(control);
      changed = changed || shown != settings_check::Shown(controls[i]);
      check(
        "Setting \"" + control->objectName().toStdString() + "\" to \"" + shown.toStdString() +
        "\"", *plugin);
    }
    if (changed) {
      result.settings++;
      changes.back()(settings_check::Controls(*all_changed, ignored)[i]);
    }
  }
  check("Changing everything", *all_changed);
  return result;
}
}  // namespace mapviz

#endif  // MAPVIZ__SETTINGS_CHECK_HPP_
