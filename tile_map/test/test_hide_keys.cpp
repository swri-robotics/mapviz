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
#include <QString>

#include <initializer_list>
#include <string>

#include <tile_map/hide_keys.hpp>

namespace
{
std::string Hide(const char * text)
{
  return tile_map::HideKeys(QString::fromUtf8(text)).toStdString();
}
}  // namespace

TEST(HideKeys, HidesTheKeysOfTheBuiltInSources)
{
  EXPECT_EQ(
    "https://basemaps.cartocdn.com/rastertiles/voyager/3/4/5.png?key=...",
    Hide("https://basemaps.cartocdn.com/rastertiles/voyager/3/4/5.png?key=se-cr_et"));
  EXPECT_EQ(
    "https://tiles.stadiamaps.com/tiles/stamen_toner/3/4/5.png?api_key=...",
    Hide("https://tiles.stadiamaps.com/tiles/stamen_toner/3/4/5.png?api_key=secret"));
}

TEST(HideKeys, KeepsNumbersThatIdentifyTheTile)
{
  EXPECT_EQ(
    "https://example.com/tile?set=...&zoom=3&x=4&y=-5&subscription-key=...",
    Hide("https://example.com/tile?set=imagery&zoom=3&x=4&y=-5&subscription-key=secret"));
  // Too long for a tile's coordinate, so it may be a key.
  EXPECT_EQ("https://example.com/?key=...", Hide("https://example.com/?key=12345678901"));
}

TEST(HideKeys, HidesValuesWithoutANameAndWithSeparatorsInside)
{
  EXPECT_EQ("https://example.com/1.png?...", Hide("https://example.com/1.png?secret"));
  EXPECT_EQ("https://example.com/?key=...", Hide("https://example.com/?key=sec=ret)#x?y"));
}

TEST(HideKeys, HidesUserNamesAndPasswords)
{
  EXPECT_EQ(
    "https://example.com:8080/3/4/5.png",
    Hide("https://user:p@ss@example.com:8080/3/4/5.png"));
}

TEST(HideKeys, HidesKeysInsideAMessage)
{
  EXPECT_EQ(
    "Error transferring https://example.com/1.png?key=... - server replied: Not Found",
    Hide("Error transferring https://example.com/1.png?key=secret - server replied: Not Found"));
  EXPECT_EQ(
    "http://a.com/?k=... to http://b.com/?k=...",
    Hide("http://a.com/?k=secret to http://b.com/?k=secret"));
}

TEST(HideKeys, LeavesOtherTextAlone)
{
  for (const char * text : {
    "", "Connection refused", "Is it working? a=b", "https://example.com/3/4/5.png",
    "file:///home/me/tiles/3/4/5.png", "https://example.com/@me/5.png"})
  {
    EXPECT_EQ(text, Hide(text));
  }
}
