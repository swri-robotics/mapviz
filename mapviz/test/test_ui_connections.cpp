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

#include <gtest/gtest.h>
#include <QFile>
#include <QIODevice>
#include <QSet>
#include <QString>
#include <QXmlStreamReader>

#include <vector>

namespace
{
struct Connection
{
  QString sender;
  QString signal;
};

/// The checkable actions in a .ui file, and its signal connections.
struct UiFile
{
  QSet<QString> checkable_actions;
  std::vector<Connection> connections;
};

UiFile Parse(const QString & path)
{
  UiFile ui;
  QFile file(path);
  EXPECT_TRUE(file.open(QIODevice::ReadOnly)) << path.toStdString();
  QXmlStreamReader xml(&file);

  QString action;
  QString property;
  Connection connection;
  QString element;
  while (!xml.atEnd()) {
    xml.readNext();
    if (xml.isStartElement()) {
      element = xml.name().toString();
      if (element == "action") {
        action = xml.attributes().value("name").toString();
      } else if (element == "property") {
        property = xml.attributes().value("name").toString();
      } else if (element == "connection") {
        connection = Connection();
      }
    } else if (xml.isEndElement()) {
      const QString name = xml.name().toString();
      if (name == "action") {
        action.clear();
      } else if (name == "property") {
        property.clear();
      } else if (name == "connection") {
        ui.connections.push_back(connection);
      }
      element.clear();
    } else if (xml.isCharacters() && !xml.isWhitespace()) {
      const QString text = xml.text().toString();
      if (!action.isEmpty() && property == "checkable" && element == "bool" && text == "true") {
        ui.checkable_actions.insert(action);
      } else if (element == "sender") {
        connection.sender = text;
      } else if (element == "signal") {
        connection.signal = text;
      }
    }
  }
  EXPECT_FALSE(xml.hasError()) << xml.errorString().toStdString();
  return ui;
}
}  // namespace

TEST(UiConnections, CheckableActionsFollowToggled)
{
  // triggered(bool) only fires when the user clicks.  A setting restored from
  // a config with setChecked() emits only toggled(bool), so the Show Capture
  // Tools action left the toolbar as it was (#1014).
  const UiFile ui = Parse(MAPVIZ_UI_FILE);
  ASSERT_FALSE(ui.checkable_actions.isEmpty());
  ASSERT_FALSE(ui.connections.empty());

  int checked = 0;
  for (const Connection & connection : ui.connections) {
    if (ui.checkable_actions.contains(connection.sender)) {
      EXPECT_EQ("toggled(bool)", connection.signal.toStdString()) <<
        connection.sender.toStdString();
      checked++;
    }
  }
  EXPECT_GT(checked, 0);
}
