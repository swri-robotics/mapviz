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

#include <tile_map/hide_keys.hpp>

#include <QChar>
#include <QList>
#include <QRegularExpression>
#include <QRegularExpressionMatch>
#include <QString>
#include <QStringList>

namespace tile_map
{
namespace
{
QString HideKeysInUrl(QString url)
{
  // The user name and password in https://user:password@example.com/.
  static const QRegularExpression user_info("(://)[^/?#]*@");
  url.replace(user_info, "\\1");

  const int query = static_cast<int>(url.indexOf('?')) + 1;
  if (query == 0) {
    return url;
  }
  static const QRegularExpression number("^-?[0-9]{1,10}$");
  QStringList parameters = url.mid(query).split('&');
  for (QString & parameter : parameters) {
    // Without a name, the whole parameter is the value.
    const int value = static_cast<int>(parameter.indexOf('=')) + 1;
    if (!number.match(parameter.mid(value)).hasMatch()) {
      parameter = parameter.left(value) + "...";
    }
  }
  return url.left(query) + parameters.join('&');
}
}  // namespace

QString HideKeys(const QString & text)
{
  static const QRegularExpression url("[A-Za-z][A-Za-z0-9+.-]*://\\S+");
  QString hidden;
  int end = 0;
  for (QRegularExpressionMatch match = url.match(text); match.hasMatch();
    match = url.match(text, end))
  {
    const int start = static_cast<int>(match.capturedStart());
    hidden += text.mid(end, start - end) + HideKeysInUrl(match.captured());
    end = static_cast<int>(match.capturedEnd());
  }
  return hidden + text.mid(end);
}
}  // namespace tile_map
