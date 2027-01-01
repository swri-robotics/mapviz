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

#include <gtest/gtest.h>
#include <QDir>
#include <QFile>
#include <QIODevice>
#include <QString>
#include <QTemporaryDir>

#include <ctime>
#include <string>

#include <mapviz/capture_filename.hpp>

using mapviz::CaptureFilename;

namespace
{
/// Noon on January 2, 2027, in the local time zone.
std::time_t Noon()
{
  std::tm time{};
  time.tm_year = 2027 - 1900;
  time.tm_mon = 0;
  time.tm_mday = 2;
  time.tm_hour = 12;
  time.tm_isdst = -1;
  return std::mktime(&time);
}

void Create(const std::string & path)
{
  QFile file(QString::fromStdString(path));
  ASSERT_TRUE(file.open(QIODevice::WriteOnly)) << path;
}
}  // namespace

TEST(CaptureFilename, IsNamedAfterTheTime)
{
  const QTemporaryDir folder;
  const std::string directory = folder.path().toStdString();
  EXPECT_EQ(
    directory + "/mapviz_20270102T120000.png", CaptureFilename(directory, ".png", Noon()));
  EXPECT_EQ(
    directory + "/mapviz_20270102T120001.avi", CaptureFilename(directory, ".avi", Noon() + 1));
}

TEST(CaptureFilename, DoesNotReplaceOneFromTheSameSecond)
{
  // The second of two screenshots taken within a second replaced the first
  // (#1367).
  const QTemporaryDir folder;
  const std::string directory = folder.path().toStdString();
  const std::string base = directory + "/mapviz_20270102T120000";
  for (const std::string name : {".png", "_2.png", "_3.png"}) {
    const std::string path = CaptureFilename(directory, ".png", Noon());
    EXPECT_EQ(base + name, path);
    Create(path);
  }

  // A video from the same second doesn't clash with them.
  EXPECT_EQ(base + ".avi", CaptureFilename(directory, ".avi", Noon()));
}

TEST(CaptureFilename, ExpandsTheHomeDirectory)
{
  const std::string home = QDir::homePath().toStdString();
  // Long ago, so that there is no such file.
  const std::string name = CaptureFilename("~", ".png", 0);
  EXPECT_EQ(CaptureFilename(home, ".png", 0), name);
  EXPECT_EQ(0u, name.rfind(home + "/mapviz_", 0)) << name;
  EXPECT_EQ(0u, CaptureFilename("~/captures", ".png", 0).rfind(home + "/captures/mapviz_", 0));
}
