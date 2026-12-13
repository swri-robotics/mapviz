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
#include <QApplication>

#include <atomic>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <mapviz_plugins/robot_model_plugin.hpp>

namespace mapviz_plugins
{
class RobotModelPluginTest : public ::testing::Test
{
protected:
  /// Starts a bake thread that is still running when the test continues.
  static void StartBake(RobotModelPlugin & plugin, std::atomic_bool & finished)
  {
    plugin.bake_thread_ = std::thread(
      [&finished]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        finished = true;
      });
  }
};
}  // namespace mapviz_plugins

using mapviz_plugins::RobotModelPluginTest;

TEST_F(RobotModelPluginTest, DestroyingItWaitsForTheBakeThread)
{
  // rqt could destroy the display without shutting it down, and destroying
  // the still joinable thread called std::terminate() (#1025).
  std::atomic_bool finished{false};
  auto plugin = std::make_unique<mapviz_plugins::RobotModelPlugin>();
  StartBake(*plugin, finished);
  plugin.reset();
  EXPECT_TRUE(finished);
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
