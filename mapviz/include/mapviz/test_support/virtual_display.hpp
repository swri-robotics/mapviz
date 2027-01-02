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
#ifndef MAPVIZ__TEST_SUPPORT__VIRTUAL_DISPLAY_HPP_
#define MAPVIZ__TEST_SUPPORT__VIRTUAL_DISPLAY_HPP_

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif

#include <csignal>
#include <cstdlib>
#include <string>

namespace mapviz
{
namespace test_support
{
/// For the tests of mapviz and of packages with displays for it.  It needs the xvfb
/// package.
///
/// Gives a test a display of its own, where OpenGL works even without a screen or a
/// graphics card, and where its windows don't get in the way.  Make it before the
/// QApplication.  Without Xvfb, Qt draws to memory, where OpenGL doesn't work.
class VirtualDisplay
{
public:
  VirtualDisplay()
  {
    setenv("QT_QPA_PLATFORM", "offscreen", 1);
    // Given a display, Qt connects to the session's D-Bus for screen readers.  Keep
    // it away from the user's, and from starting one, which leaks memory in libdbus
    // when that fails.
    setenv("DBUS_SESSION_BUS_ADDRESS", "disabled:", 1);
    int number[2];
    if (pipe(number) != 0) {
      return;
    }
    server_ = fork();
    if (server_ == 0) {
#ifdef __linux__
      // Don't outlive a test that crashes.
      prctl(PR_SET_PDEATHSIG, SIGTERM);
#endif
      close(number[0]);
      const std::string fd = std::to_string(number[1]);
      execlp(
        "Xvfb", "Xvfb", "-displayfd", fd.c_str(), "-screen", "0", "1024x1024x24",
        static_cast<char *>(nullptr));
      _exit(1);
    }
    close(number[1]);
    // It writes the number of its display once it is ready.
    std::string display = ":";
    for (char digit; read(number[0], &digit, 1) == 1 && digit != '\n'; ) {
      display += digit;
    }
    close(number[0]);
    if (display.size() > 1) {
      setenv("DISPLAY", display.c_str(), 1);
      setenv("QT_QPA_PLATFORM", "xcb", 1);
    }
  }

  ~VirtualDisplay()
  {
    if (server_ > 0) {
      kill(server_, SIGTERM);
      waitpid(server_, nullptr, 0);
    }
  }

  VirtualDisplay(const VirtualDisplay &) = delete;
  VirtualDisplay & operator=(const VirtualDisplay &) = delete;

private:
  pid_t server_ = -1;
};
}  // namespace test_support
}  // namespace mapviz

#endif  // MAPVIZ__TEST_SUPPORT__VIRTUAL_DISPLAY_HPP_
