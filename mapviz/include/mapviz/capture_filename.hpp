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

#ifndef MAPVIZ__CAPTURE_FILENAME_HPP_
#define MAPVIZ__CAPTURE_FILENAME_HPP_

#include <QDir>
#include <QFileInfo>
#include <QString>

#include <ctime>
#include <iomanip>
#include <sstream>
#include <string>

namespace mapviz
{
/// The file to save a screenshot or video in, named after @p time, to the
/// second.  If that file exists, as when two are taken within a second, a
/// number is added so that it isn't replaced.
///
/// @p directory can start with "~" for the home directory.
inline std::string CaptureFilename(
  const std::string & directory, const std::string & extension, std::time_t time)
{
  std::stringstream filename;
  filename << directory << "/mapviz_" << std::put_time(std::localtime(&time), "%Y%m%dT%H%M%S");
  std::string base = filename.str();
  if (base.rfind("~/", 0) == 0) {
    // Without $HOME, this is the root directory.
    base.replace(0, 1, QDir::homePath().toStdString());
  }

  std::string path = base + extension;
  for (int number = 2; QFileInfo::exists(QString::fromStdString(path)); ++number) {
    path = base + "_" + std::to_string(number) + extension;
  }
  return path;
}
}  // namespace mapviz

#endif  // MAPVIZ__CAPTURE_FILENAME_HPP_
