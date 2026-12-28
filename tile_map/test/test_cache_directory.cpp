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
#include <QCoreApplication>
#include <QDir>  // IWYU pragma: keep
#include <QString>
#include <QTemporaryDir>

#include <cstdlib>
#include <string>

#include <tile_map/cache_directory.hpp>

// The caches used to be fixed directories in /tmp, shared by every user on the
// machine and cleared on reboot (#1027).
#ifdef __APPLE__
TEST(CacheDirectory, IsInTheUsersCacheDirectory)
{
  // macOS has no XDG_CACHE_HOME.
  const QString caches = QDir::homePath() + "/Library/Caches";
  EXPECT_EQ(caches + "/mapviz/tile_map/tiles", tile_map::CacheDirectory("tiles"));
  EXPECT_EQ(caches + "/mapviz/tile_map/buildings", tile_map::CacheDirectory("buildings"));
}
#else
TEST(CacheDirectory, IsInTheUsersCacheDirectory)
{
  QTemporaryDir cache_home;
  ASSERT_TRUE(cache_home.isValid());
  const char * original = std::getenv("XDG_CACHE_HOME");
  const std::string saved = original != nullptr ? original : "";
  setenv("XDG_CACHE_HOME", cache_home.path().toStdString().c_str(), 1);

  EXPECT_EQ(cache_home.path() + "/mapviz/tile_map/tiles", tile_map::CacheDirectory("tiles"));
  EXPECT_EQ(
    cache_home.path() + "/mapviz/tile_map/buildings", tile_map::CacheDirectory("buildings"));

  if (original == nullptr) {
    unsetenv("XDG_CACHE_HOME");
  } else {
    setenv("XDG_CACHE_HOME", saved.c_str(), 1);
  }
}
#endif

TEST(CacheDirectory, IsNotInTmp)
{
  unsetenv("XDG_CACHE_HOME");
  EXPECT_FALSE(tile_map::CacheDirectory("tiles").startsWith("/tmp/"));
}

int main(int argc, char ** argv)
{
  QCoreApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
