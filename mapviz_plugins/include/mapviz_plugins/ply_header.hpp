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

#ifndef MAPVIZ_PLUGINS__PLY_HEADER_HPP_
#define MAPVIZ_PLUGINS__PLY_HEADER_HPP_

#include <cctype>
#include <cstdint>
#include <istream>
#include <limits>
#include <sstream>
#include <string>

namespace mapviz_plugins
{
/// Returns false for a PLY mesh whose header declares more elements than
/// there are bytes after the header.
///
/// Assimp allocates every element a PLY header declares before it reads one,
/// so a 115 byte file that declares 4294967295 vertices makes it fill 48 GB
/// (https://github.com/assimp/assimp/issues/7160).  Each element takes at
/// least one byte in both the ASCII and the binary formats.  @p in is read
/// from its start, and @p size is its length in bytes.  Anything that is not
/// a PLY file, or that has no end to its header, is left for Assimp to judge.
inline bool PlyCountsFitFile(std::istream & in, std::uintmax_t size)
{
  char magic[3] = {};
  if (!in.read(magic, sizeof(magic)) ||
    std::tolower(static_cast<unsigned char>(magic[0])) != 'p' ||
    std::tolower(static_cast<unsigned char>(magic[1])) != 'l' ||
    std::tolower(static_cast<unsigned char>(magic[2])) != 'y')
  {
    return true;
  }
  // Larger than any file, and small enough to add a count to without overflow.
  const std::uint64_t too_many = std::numeric_limits<std::uint64_t>::max() / 4;
  std::uint64_t declared = 0;
  std::uintmax_t header_size = sizeof(magic);
  std::string line;
  while (std::getline(in, line)) {
    header_size += line.size() + (in.eof() ? 0 : 1);
    std::istringstream words(line);
    std::string keyword;
    words >> keyword;
    if (keyword == "end_header") {
      return header_size <= size && declared <= size - header_size;
    }
    if (keyword != "element") {
      continue;
    }
    std::string name;
    std::string count;
    words >> name >> count;
    std::uint64_t n = 0;
    for (const char c : count) {
      if (!std::isdigit(static_cast<unsigned char>(c))) {
        break;
      }
      n = n * 10 + static_cast<std::uint64_t>(c - '0');
      if (n >= too_many) {
        break;
      }
    }
    declared = declared + n >= too_many ? too_many : declared + n;
  }
  return true;
}
}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__PLY_HEADER_HPP_
