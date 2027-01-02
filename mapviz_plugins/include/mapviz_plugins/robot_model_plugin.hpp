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
// *****************************************************************************

#ifndef MAPVIZ_PLUGINS__ROBOT_MODEL_PLUGIN_HPP_
#define MAPVIZ_PLUGINS__ROBOT_MODEL_PLUGIN_HPP_

#include <QColor>
#include <QObject>
#include <QOpenGLBuffer>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QOffscreenSurface>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <mapviz/config_widget_holder.hpp>
#include <mapviz/mapviz_plugin.hpp>
#include <mapviz/texture.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Vector3.hpp>
#include "ui_robot_model_config.h"  // NOLINT(build/include_subdir)

namespace mapviz_plugins
{

class RobotModelPlugin : public mapviz::MapvizPlugin
{
  Q_OBJECT

  /// The unit test fixture hands the plugin a bake thread directly.
  friend class RobotModelPluginTest;

public:
  // Holds a diffuse texture image plus its lazy-uploaded GL texture.
  // Shared via shared_ptr so the GL texture persists across Transform()
  // rebuilds.  It belongs to the bake thread while a bake is running, and to
  // the GUI thread the rest of the time.
  struct TextureData
  {
    std::vector<uint8_t> rgb_data;  // RGB8, row-major, top-row first
    int width{0};
    int height{0};
    mutable mapviz::Texture gl_texture{
      mapviz::Texture::Scaling::Mipmapped, mapviz::Texture::Edges::Repeat};
  };

  struct LinkGeometry
  {
    struct MeshFace
    {
      std::array<tf2::Vector3, 3> verts;       // root_link frame
      std::array<float, 3> brightness;         // per-vertex Lambert [0,1]
      std::array<std::array<float, 2>, 3> uvs;  // per-vertex UV (u, v); v=0 is image top
      std::optional<size_t> texture;  // index into textures; none for a flat color
      // Whether it faces up, seen from straight above (counterclockwise when
      // projected onto the ground).  The top-down view draws only these.
      bool faces_up{true};
      QColor color;  // flat color, used without a texture
    };

    // Common:
    QColor color;    // URDF material color (tints texture or fills solid geom)
    std::string name;

    // Mesh-only:
    std::vector<MeshFace> mesh_faces;
    std::vector<std::shared_ptr<TextureData>> textures;  // each part can have its own
  };

  /// One corner of a triangle drawn in 2.5D: position in the root-link frame,
  /// texture coordinates, and color with its shading.
  struct Vertex25d
  {
    float x, y, z;
    float u, v;
    std::array<uint8_t, 4> rgba;
  };

  /// A run of triangles drawn with one texture, or none.
  struct Batch25d
  {
    std::shared_ptr<TextureData> texture;  // null for plain colors
    size_t first{0};
    size_t count{0};
  };

  /// The whole model, ready to draw in 2.5D.
  struct Model25d
  {
    std::vector<Vertex25d> vertices;
    std::vector<Batch25d> batches;
    double min_z{0.0};   // lowest point, which is put on the ground
    double radius{0.0};  // farthest point from the root link, in any direction
  };

  /// Builds the 2.5D model from the link geometry.  Every face is kept, since
  /// leaning shows the sides too.
  static Model25d BuildModel25d(const std::vector<LinkGeometry> & geoms);

  /// The pixel size of the texture baked for a model @p width by @p height
  /// meters across, at @p scale meters per pixel: 1.5 pixels per screen pixel
  /// along the longer side, at most @p max_size, and at least 1 by 1.
  static std::pair<int, int> BakeTextureSize(
    double width, double height, double scale, int max_size);

  RobotModelPlugin();
  ~RobotModelPlugin() override;

  bool Initialize(QOpenGLWidget * canvas) override;
  void Shutdown() override;
  void ReleaseGl() override;
  QWidget * GetConfigWidget(QWidget * parent) override;

protected:
  void Draw(double x, double y, double scale) override;

  void Transform() override;

  void LoadConfig(const YAML::Node & node, const std::string & path) override;

  void SaveConfig(YAML::Emitter & emitter, const std::string & path) override;

  void PrintError(const std::string & message) override;
  void PrintInfo(const std::string & message) override;
  void PrintWarning(const std::string & message) override;

protected Q_SLOTS:
  void SelectTopic();
  void TopicEdited();
  void DrawIcon();
  void SourceChanged(int index);
  void BrowseFile();
  void FileEdited();
  void Render25dToggled();

private:
  struct BakeResult
  {
    GLuint texture{0};  // 0 if there is nothing to draw
    double bbox_min_x{0}, bbox_max_x{0};
    double bbox_min_y{0}, bbox_max_y{0};
    double baked_scale{0};
    bool was_offscreen{false};
    bool was_at_cap{false};
    int canvas_max_dim{0};
    bool ready{false};
  };

  /// robot_description is latched, so by default subscribe reliably with
  /// transient_local durability to get the last description immediately.
  static rmw_qos_profile_t DescriptionQos();
  void connectCallback(const std::string & topic, const rmw_qos_profile_t & qos);

  // Called on the GUI thread by Subscribe(); owns all plugin state.
  void handleDescription(const std_msgs::msg::String::ConstSharedPtr description);
  /// Replaces the model with the one in @p xml, or with none if it can't be
  /// loaded.
  void parseUrdf(const std::string & xml);
  /// Stops drawing the current model, if there is one.
  void ClearModel();
  /// Draws the model in 2.5D, with the canvas's lean.  Needs the GL context,
  /// and no bake running.
  void Draw25d(double x, double y, double scale);
  /// Uses the image of the last bake from now on, if it has finished.  Needs the
  /// GL context, and geometry_mutex_ locked.
  void AdoptBakedImage();
  /// Works out where on the map the image goes.  Call it with geometry_mutex_
  /// locked.
  void PlaceDisplayImage();
  /// Frees the image that is being drawn from above, if there is one.  Needs the GL
  /// context, and geometry_mutex_ locked.
  void FreeDisplayImage();
  /// Frees the top-down image, which 2.5D doesn't use.  Needs the GL context,
  /// and no bake running.
  void FreeBakedImage();
  /// Has the GL textures of the current geometries freed on the next frame.
  /// Call it, with geometry_mutex_ locked, before replacing the geometries.
  void RetireTextures();
  /// Frees the GL textures of URDF textures no longer used, unless a bake is
  /// running.  Needs the GL context.
  void FreeRetiredTextures();
  void rebakeRaster(
    const std::vector<LinkGeometry> & geoms, double scale,
    int canvas_max_dim, bool off_screen);

  Ui::robot_model_config ui_;
  mapviz::ConfigWidgetHolder config_widget_;

  std::string topic_;
  rmw_qos_profile_t qos_;
  std::string file_path_;
  std::string root_link_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;

  mutable std::mutex geometry_mutex_;
  std::vector<LinkGeometry> geometries_;  // root_link frame, built at parse time
  bool has_description_{false};

  // Display state (main thread only):
  GLuint display_texture_{0};
  double display_bbox_min_x_{0}, display_bbox_max_x_{0};
  double display_bbox_min_y_{0}, display_bbox_max_y_{0};
  double baked_scale_{0};
  bool baked_offscreen_{false};
  bool baked_at_cap_{false};
  int baked_canvas_max_dim_{0};
  std::array<std::pair<double, double>, 4> drawn_quad_corners_;
  bool drawn_quad_valid_{false};

  // 2.5D (main thread only, except as noted):
  swri_transform_util::Transform root_transform_;  // root link to target frame; geometry_mutex_
  bool root_transform_valid_{false};  // geometry_mutex_
  bool model_25d_dirty_{true};        // geometry_mutex_
  Model25d model_25d_;
  bool upload_25d_{false};
  QOpenGLBuffer buffer_25d_{QOpenGLBuffer::VertexBuffer};

  // URDF textures from a replaced description, whose GL textures are freed on
  // the next frame without a bake running (geometry_mutex_).
  std::vector<std::shared_ptr<TextureData>> retired_textures_;

  // Background bake coordination:
  std::mutex bake_result_mutex_;
  BakeResult pending_bake_;
  std::atomic<bool> bake_in_progress_{false};
  std::atomic<bool> urdf_dirty_{true};
  std::thread bake_thread_;

  /// The canvas's context, for the bake thread to share textures with.
  QOpenGLContext * main_gl_context_{nullptr};
  QOffscreenSurface * offscreen_surface_{nullptr};
};

}  // namespace mapviz_plugins

#endif  // MAPVIZ_PLUGINS__ROBOT_MODEL_PLUGIN_HPP_
