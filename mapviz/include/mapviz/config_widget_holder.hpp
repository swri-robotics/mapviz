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

#ifndef MAPVIZ__CONFIG_WIDGET_HOLDER_HPP_
#define MAPVIZ__CONFIG_WIDGET_HOLDER_HPP_

#include <QPointer>
#include <QWidget>

namespace mapviz
{
/**
 * Holds a plugin's config widget, and deletes it with the plugin unless
 * Mapviz has taken it.
 *
 * A plugin builds its config widget without a parent.  Mapviz gives it one,
 * the display's panel, through GetConfigWidget(), and from then on the panel
 * owns it.  A plugin destroyed before that, as one whose display fails to
 * load or one a test builds, would otherwise leak the widget and everything
 * in it.  A widget Qt has already deleted is never touched.
 */
class ConfigWidgetHolder
{
public:
  explicit ConfigWidgetHolder(QWidget * widget)
  : widget_(widget)
  {
  }

  ~ConfigWidgetHolder()
  {
    if (widget_ && !widget_->parent()) {
      delete widget_.data();
    }
  }

  ConfigWidgetHolder(const ConfigWidgetHolder &) = delete;
  ConfigWidgetHolder & operator=(const ConfigWidgetHolder &) = delete;

  QWidget * get() const {return widget_.data();}
  QWidget * operator->() const {return widget_.data();}
  // Implicit, so plugin code can keep passing the holder where a QWidget *
  // goes (setupUi(), dialog parents).
  operator QWidget *() const {return widget_.data();}  // NOLINT(runtime/explicit)

private:
  QPointer<QWidget> widget_;
};
}  // namespace mapviz

#endif  // MAPVIZ__CONFIG_WIDGET_HOLDER_HPP_
