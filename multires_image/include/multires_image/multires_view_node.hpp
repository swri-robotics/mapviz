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

#ifndef MULTIRES_IMAGE__MULTIRES_VIEW_NODE_HPP_
#define MULTIRES_IMAGE__MULTIRES_VIEW_NODE_HPP_

// QT libraries
#include <QMainWindow>
#include <QObject>
#include <QWidget>
#include <Qt>

// C++ standard libraries
#include <atomic>
#include <memory>
#include <string>
#include <thread>

// ROS libraries
#include <rclcpp/rclcpp.hpp>
#include <multires_image/tile_set.hpp>

namespace multires_image
{
class MultiresViewNode : public QMainWindow
{
  Q_OBJECT

public:
  /// ROS has to be initialized first, because this creates an executor.
  explicit MultiresViewNode(
    QWidget * parent = 0,
    Qt::WindowFlags flags = Qt::WindowFlags());
  ~MultiresViewNode() override;

  void showEvent(QShowEvent * event) override;

  void Initialize();

  void Spin();

private:
  void SpinLoop();

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
  std::atomic<bool> spinning_;

  bool initialized_;

  std::string image_path_;

  std::unique_ptr<TileSet> tile_set_;
};
}  // namespace multires_image

#endif  // MULTIRES_IMAGE__MULTIRES_VIEW_NODE_HPP_
