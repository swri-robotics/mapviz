// *****************************************************************************
//
// Copyright (c) 2014, Southwest Research Institute® (SwRI®)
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

/**
 * \file
 *
 * multires_image::MultiresViewNode. Description.
 *   - \b Parameters
 *      - \e "node_name"/image_path <tt>[string]</tt> - Description. [""]
 */

#include <multires_image/multires_view_node.hpp>

// QT libraries
#include <QApplication>
#include <QMessageBox>

#include <chrono>
#include <memory>
#include <string>

#include <multires_image/QGLMap.hpp>
#include <multires_image/tile_set.hpp>

namespace multires_image
{
MultiresViewNode::MultiresViewNode(QWidget * parent, Qt::WindowFlags flags)
: QMainWindow(parent, flags)
  , node_(nullptr)
  , spinning_(false)
  , initialized_(false)
{
  setCentralWidget(new QGLMap());
  this->setMinimumSize(640, 480);
}

MultiresViewNode::~MultiresViewNode()
{
  // The thread uses the node and the executor, so stop it before they're destroyed.
  spinning_ = false;
  if (thread_.joinable()) {
    thread_.join();
  }

  // The map loads tiles from the tile set until they're removed, and is deleted
  // after it.
  qobject_cast<QGLMap *>(centralWidget())->RemoveTiles();
}

void MultiresViewNode::Spin()
{
  if (!thread_.joinable()) {
    spinning_ = true;
    thread_ = std::thread(&MultiresViewNode::SpinLoop, this);
  }
}

void MultiresViewNode::SpinLoop()
{
  while (spinning_ && rclcpp::ok()) {
    // Waits for work, but not so long that closing the window takes a while.
    executor_.spin_once(std::chrono::milliseconds(100));
  }
}

void MultiresViewNode::showEvent([[maybe_unused]] QShowEvent * event)
{
  Initialize();
}

void MultiresViewNode::Initialize()
{
  if (!initialized_) {
    node_ = std::make_shared<rclcpp::Node>("multires_view_node");
    executor_.add_node(node_);

    node_->declare_parameter("image_path", "");

    node_->get_parameter("image_path", image_path_);

    tile_set_ = std::make_unique<TileSet>(image_path_);

    if (tile_set_->Load()) {
      QGLMap * glMap = qobject_cast<QGLMap *>(centralWidget());
      glMap->SetTiles(tile_set_.get());
      glMap->UpdateView();
    } else {
      QMessageBox::warning(this, "Error", "Failed to load tiles.");
    }

    Spin();

    initialized_ = true;
  }
}
}  // namespace multires_image

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Initialize QT
  QApplication app(argc, argv);

  int result = 0;
  {
    multires_image::MultiresViewNode node;
    node.show();

    result = QApplication::exec();
  }

  // Shut down after the window is gone, but before main() returns.  Otherwise ROS
  // shuts itself down while the program exits, which can crash because the logging
  // library may have been cleaned up already.
  rclcpp::shutdown();
  return result;
}
