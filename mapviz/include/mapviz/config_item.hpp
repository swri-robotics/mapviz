// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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

#ifndef MAPVIZ__CONFIG_ITEM_HPP_
#define MAPVIZ__CONFIG_ITEM_HPP_

// QT libraries
#include <QWidget>
#include <QEvent>  // IWYU pragma: keep
#include <QLabel>  // IWYU pragma: keep
#include <QMouseEvent>  // IWYU pragma: keep
#include <QResizeEvent>  // IWYU pragma: keep
#include <QListWidgetItem>
#include <QAction>
#include <QContextMenuEvent>  // IWYU pragma: keep
#include <QObject>
#include <QString>
#include <Qt>

// C++ standard libraries
#include <string>  // IWYU pragma: keep
#include <vector>  // IWYU pragma: keep

// Auto-generated UI files
#include "ui/ui_configitem.h"

namespace mapviz
{
/// Brings a plugin's config form in line with mapviz's layout conventions:
/// spin boxes sized to their contents with arrow buttons, color swatches that
/// grow with the font, and no empty space reserved by vertical spacers.
/// Layout and appearance only.
void NormalizeConfigForm(QWidget * widget);

class ConfigItem : public QWidget
{
  Q_OBJECT

public:
  explicit ConfigItem(QWidget * parent = nullptr, Qt::WindowFlags flags = Qt::WindowFlags());
  ~ConfigItem() override = default;

  void SetName(QString name);
  void SetType(QString type);
  void SetWidget(QWidget * widget);

  void SetListItem(QListWidgetItem * item) {item_ = item;}
  bool Collapsed() const {return ui_.content->isHidden();}

  /// Highlights this item as the one the Duplicate / Remove / Rename buttons
  /// act on.  Purely cosmetic.
  void SetSelected(bool selected);

  /// Redraws what depends on the font size or display scale (the chevron,
  /// color swatches); called when either changes.
  void RefreshAppearance();

  QString Name() const {return name_;}

  Ui::configitem ui_;

Q_SIGNALS:
  void UpdateSizeHint();
  void ToggledDraw(QListWidgetItem * plugin, bool visible);
  void DuplicateRequest(QListWidgetItem * plugin);
  void RemoveRequest(QListWidgetItem * plugin);
  /// The display's name changed, by SetName() or the user renaming it.
  void NameChanged(QListWidgetItem * plugin, const QString & name);

public Q_SLOTS:
  void Hide();
  void EditName();
  void Duplicate();
  void Remove();
  void ToggleDraw(bool toggled);

private:
  void contextMenuEvent(QContextMenuEvent * event) override;
  void resizeEvent(QResizeEvent * event) override;
  void changeEvent(QEvent * event) override;
  bool event(QEvent * event) override;
  void updateNameLabel();
  void updateCollapseIndicator();
  void restyle();

protected:
  QListWidgetItem * item_;
  QString name_;
  QString type_;
  QString full_label_text_;
  QAction * edit_name_action_;
  QAction * duplicate_item_action_;
  QAction * remove_item_action_;
  bool visible_;
};
}   // namespace mapviz

#endif  // MAPVIZ__CONFIG_ITEM_HPP_
