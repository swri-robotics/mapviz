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

#include <mapviz_plugins/robot_model_plugin.hpp>

#include <QColor>
#include <QFileDialog>
#include <QPainter>
#include <QPen>
#include <QPixmap>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QOffscreenSurface>
#include <QBrush>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLineEdit>
#include <QList>
#include <QOpenGLWidget>
#include <QPoint>
#include <QPolygon>
#include <QPushButton>
#include <QStackedWidget>
#include <QString>
#include <QWidget>
#include <QtGlobal>

#include "assimp/color4.h"
#include "assimp/config.h"
#include "assimp/material.h"
#include "assimp/matrix4x4.h"
#include "assimp/mesh.h"
#include "assimp/types.h"
#include "assimp/vector3.h"
#include <mapviz/lean_25d.hpp>
#include <mapviz/map_canvas.hpp>
#include <mapviz/status_label.hpp>
#include <mapviz/widgets.hpp>
#include <mapviz_plugins/ply_header.hpp>
#include <mapviz_plugins/topic_select.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include "swri_transform_util/transform.h"
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include "tinyxml2.h"  // NOLINT(build/include_subdir)
#include "urdf_model/color.h"
#include "urdf_model/joint.h"
#include "urdf_model/link.h"
#include "urdf_model/pose.h"
#include "urdf_model/types.h"
#include "yaml-cpp/yaml.h"

#ifdef MAPVIZ_HAVE_URDF_MODEL_HPP
#include <urdf/model.hpp>
#else
#include "urdf/model.h"
#endif

#include <assimp/material.inl>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <qopenglext.h>

#include <assimp/Importer.hpp>
#include "ament_index_cpp/version.h"

// The version is compared arithmetically rather than with
// AMENT_INDEX_CPP_VERSION_GTE(), because cppcheck does not see this header and
// treats an unresolved function-like macro in an #if as an error, while
// unresolved object-like macros simply evaluate to 0.
#if AMENT_INDEX_CPP_VERSION_MAJOR * 100 + AMENT_INDEX_CPP_VERSION_MINOR >= 113
#include <ament_index_cpp/get_package_share_path.hpp>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <system_error>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

PLUGINLIB_EXPORT_CLASS(
  mapviz_plugins::RobotModelPlugin,
  mapviz::MapvizPlugin)

namespace mapviz_plugins
{

namespace
{

std::string resolveUri(const std::string & uri)
{
  if (uri.substr(0, 10) == "package://") {
    const std::string no_scheme = uri.substr(10);
    const size_t slash = no_scheme.find('/');
    if (slash == std::string::npos) {
      return {};
    }
    const std::string pkg = no_scheme.substr(0, slash);
    const std::string rel = no_scheme.substr(slash + 1);
    try {
#if AMENT_INDEX_CPP_VERSION_MAJOR * 100 + AMENT_INDEX_CPP_VERSION_MINOR >= 113
      return (ament_index_cpp::get_package_share_path(pkg) / rel).string();
#else
      return ament_index_cpp::get_package_share_directory(pkg) + "/" + rel;
#endif
    } catch (...) {
      return {};
    }
  }
  if (uri.substr(0, 7) == "file://") {
    return uri.substr(7);
  }
  return uri;
}

struct FaceData
{
  std::array<tf2::Vector3, 3> verts;
  std::array<float, 3> brightness;
  std::array<std::array<float, 2>, 3> uvs;
  std::optional<size_t> texture;  // index into LoadedMesh::textures
  bool faces_up{true};
  QColor color;
};

struct LoadedMesh
{
  std::vector<FaceData> faces;
  std::vector<std::shared_ptr<RobotModelPlugin::TextureData>> textures;
};

/// The file of a texture that the mesh file @p mesh_path refers to as
/// @p texture: a package:// or file:// URI, an absolute path, or a path
/// relative to the mesh's folder.  Empty if its package isn't found.
std::string TexturePath(const std::string & mesh_path, const std::string & texture)
{
  const std::string path = resolveUri(texture);
  if (path.empty()) {return {};}
  // Appending an absolute path replaces the folder.
  return (std::filesystem::path(mesh_path).parent_path() / path).string();
}

/// Reads an image as RGB8, or returns null if it can't be read.
std::shared_ptr<RobotModelPlugin::TextureData> LoadTexture(const std::string & path)
{
  if (path.empty()) {return nullptr;}
  cv::Mat image = cv::imread(path);
  if (image.empty()) {return nullptr;}
  cv::cvtColor(image, image, cv::COLOR_BGR2RGB);
  auto texture = std::make_shared<RobotModelPlugin::TextureData>();
  texture->width = image.cols;
  texture->height = image.rows;
  texture->rgb_data.assign(image.data, image.data + image.total() * 3);
  return texture;
}

/// A mesh of a file, in one of the places where the file puts it.
struct MeshPart
{
  const aiMesh * mesh;
  /// From the mesh to the file's own frame.  This can scale and shear too.
  tf2::Transform file_T_mesh;
};

/// The meshes that the nodes of @p scene use, in the order of the nodes.  A mesh
/// that several nodes use is there once for each of them.
std::vector<MeshPart> MeshParts(const aiScene & scene)
{
  std::vector<MeshPart> parts;
  std::vector<std::pair<const aiNode *, tf2::Transform>> nodes;
  if (scene.mRootNode) {
    nodes.emplace_back(scene.mRootNode, tf2::Transform::getIdentity());
  }
  while (!nodes.empty()) {
    const auto [node, file_T_parent] = nodes.back();
    nodes.pop_back();
    const aiMatrix4x4 & m = node->mTransformation;
    const tf2::Transform file_T_node = file_T_parent * tf2::Transform(
      tf2::Matrix3x3(m.a1, m.a2, m.a3, m.b1, m.b2, m.b3, m.c1, m.c2, m.c3),
      tf2::Vector3(m.a4, m.b4, m.c4));
    for (unsigned i = 0; i < node->mNumMeshes; ++i) {
      parts.push_back({scene.mMeshes[node->mMeshes[i]], file_T_node});
    }
    // The last one added is next.
    for (unsigned i = node->mNumChildren; i > 0; --i) {
      nodes.emplace_back(node->mChildren[i - 1], file_T_node);
    }
  }
  return parts;
}

LoadedMesh loadMesh(
  const std::string & filename,
  const urdf::Vector3 & mesh_scale,
  const tf2::Transform & transform)
{
  const std::string path = resolveUri(filename);
  if (path.empty()) {return {};}
  {
    std::error_code error;
    const std::uintmax_t size = std::filesystem::file_size(path, error);
    std::ifstream file(path, std::ios::binary);
    if (!error && file && !PlyCountsFitFile(file, size)) {
      RCLCPP_WARN(
        rclcpp::get_logger("robot_model_plugin"),
        "Mesh '%s' declares more PLY elements than the file holds, will not be rendered.",
        filename.c_str());
      return {};
    }
  }

  Assimp::Importer importer;
  // Strip any per-face normals that came from the file so GenSmoothNormals
  // always regenerates them after JoinIdenticalVertices connects the topology.
  // Without this, GenSmoothNormals is a no-op (skipped when normals exist),
  // leaving flat per-triangle shading visible on curved surfaces in 2D view.
  importer.SetPropertyInteger(AI_CONFIG_PP_RVC_FLAGS, aiComponent_NORMALS);
  importer.SetPropertyFloat(AI_CONFIG_PP_GSN_MAX_SMOOTHING_ANGLE, 60.0f);
  // Assimp would turn Collada files whose up axis isn't z.  RViz doesn't.
  importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
  const aiScene * scene = importer.ReadFile(
    path, aiProcess_RemoveComponent | aiProcess_Triangulate |
    aiProcess_JoinIdenticalVertices | aiProcess_GenSmoothNormals |
    aiProcess_SortByPType | aiProcess_GenUVCoords |
    aiProcess_FlipUVs);
  if (!scene || scene->mNumMeshes == 0) {return {};}

  struct SubmeshInfo
  {
    unsigned int vert_base;
    bool mirrored;
    std::vector<std::array<unsigned int, 3>> tris;
    QColor color;
    std::optional<size_t> texture;         // index into LoadedMesh::textures
    std::vector<std::array<float, 2>> uvs;  // per-vertex UV, indexed by (tris[k] - vert_base)
  };

  std::vector<tf2::Vector3> all_verts;
  std::vector<tf2::Vector3> all_normals;
  std::vector<SubmeshInfo> submeshes;
  LoadedMesh result;
  // The index of each texture file already read, or none if it couldn't be.
  std::unordered_map<std::string, std::optional<size_t>> texture_indices;

  const tf2::Transform root_T_file = transform * tf2::Transform(
    tf2::Matrix3x3(
      mesh_scale.x, 0.0, 0.0,
      0.0, mesh_scale.y, 0.0,
      0.0, 0.0, mesh_scale.z));

  for (const auto & [mesh, file_T_mesh] : MeshParts(*scene)) {
    const tf2::Transform root_T_mesh = root_T_file * file_T_mesh;
    SubmeshInfo si;
    si.vert_base = static_cast<unsigned int>(all_verts.size());
    // Mirroring a mesh turns its triangles around, so that they would face
    // inward.
    si.mirrored = root_T_mesh.getBasis().determinant() < 0.0;
    // Normals take the inverse transpose, to handle scales that differ between
    // the axes.  This is that without its length, which they don't need, so it
    // also works if a scale is 0.
    const tf2::Matrix3x3 normal_matrix =
      root_T_mesh.getBasis().adjoint().transpose().scaled(
      si.mirrored ? tf2::Vector3(-1.0, -1.0, -1.0) : tf2::Vector3(1.0, 1.0, 1.0));

    if (mesh->mMaterialIndex < scene->mNumMaterials) {
      const aiMaterial * mat = scene->mMaterials[mesh->mMaterialIndex];
      // Load diffuse texture and scalar color independently
      aiString texPath;
      if (mat->GetTexture(aiTextureType_DIFFUSE, 0, &texPath) == AI_SUCCESS &&
        texPath.length > 0 && mesh->mTextureCoords[0] != nullptr)
      {
        const std::string texture_path = TexturePath(path, texPath.C_Str());
        const auto [entry, first_time] = texture_indices.emplace(texture_path, std::nullopt);
        if (first_time) {
          if (auto texture = LoadTexture(texture_path)) {
            entry->second = result.textures.size();
            result.textures.push_back(std::move(texture));
          }
        }
        si.texture = entry->second;
        if (si.texture) {
          si.uvs.resize(mesh->mNumVertices);
          for (unsigned v = 0; v < mesh->mNumVertices; ++v) {
            si.uvs[v] = {mesh->mTextureCoords[0][v].x,
              mesh->mTextureCoords[0][v].y};
          }
        }
      }
      // Scalar diffuse; DAE exporters often leave alpha = 0 even for opaque
      // materials, so ignore the alpha channel.
      aiColor4D c(0.f, 0.f, 0.f, 0.f);
      if (AI_SUCCESS == mat->Get(AI_MATKEY_COLOR_DIFFUSE, c) &&
        (c.r > 0.f || c.g > 0.f || c.b > 0.f))
      {
        si.color = QColor::fromRgbF(c.r, c.g, c.b);
      } else if (AI_SUCCESS == mat->Get(AI_MATKEY_BASE_COLOR, c) &&  // NOLINT(readability/braces)
        (c.r > 0.f || c.g > 0.f || c.b > 0.f))
      {
        si.color = QColor::fromRgbF(c.r, c.g, c.b);
      }
    }

    for (unsigned v = 0; v < mesh->mNumVertices; ++v) {
      const aiVector3D & vertex = mesh->mVertices[v];
      all_verts.push_back(root_T_mesh * tf2::Vector3(vertex.x, vertex.y, vertex.z));

      tf2::Vector3 nw(0.0, 0.0, 1.0);
      if (mesh->HasNormals()) {
        const aiVector3D & normal = mesh->mNormals[v];
        const tf2::Vector3 n = normal_matrix * tf2::Vector3(normal.x, normal.y, normal.z);
        const double len = n.length();
        if (len > 0.0) {
          nw = n / len;
        }
      }
      all_normals.push_back(nw);
    }
    for (unsigned f = 0; f < mesh->mNumFaces; ++f) {
      const aiFace & face = mesh->mFaces[f];
      if (face.mNumIndices == 3) {
        si.tris.push_back(
          {si.vert_base + face.mIndices[0],
            si.vert_base + face.mIndices[1],
            si.vert_base + face.mIndices[2]});
      }
    }
    submeshes.push_back(std::move(si));
  }

  if (all_verts.empty()) {return {};}

  // Lambert diffuse from a top-down light: ambient=0.35, diffuse=0.65.
  auto vbright = [](const tf2::Vector3 & n) -> float {
      return 0.35f + 0.65f * static_cast<float>(std::max(0.0, n.z()));
    };

  // The color of parts that don't have one.
  QColor base_color;
  for (const auto & si : submeshes) {
    if (si.color.isValid() && !si.texture) {base_color = si.color; break;}
  }

  for (const auto & si : submeshes) {
    for (auto tri : si.tris) {
      // Swapping two corners turns a mirrored triangle back around.
      if (si.mirrored) {std::swap(tri[1], tri[2]);}
      const tf2::Vector3 & v0 = all_verts[tri[0]];
      const tf2::Vector3 & v1 = all_verts[tri[1]];
      const tf2::Vector3 & v2 = all_verts[tri[2]];
      // The top-down view only draws triangles facing up; 2.5D draws them
      // all, since leaning shows the sides.
      const double nz = (v1.x() - v0.x()) * (v2.y() - v0.y()) -
        (v1.y() - v0.y()) * (v2.x() - v0.x());
      FaceData fd;
      fd.verts = {v0, v1, v2};
      fd.faces_up = nz > 0.0;
      fd.texture = si.texture;
      fd.color = si.color.isValid() ? si.color : base_color;
      for (int k = 0; k < 3; ++k) {
        fd.brightness[k] = vbright(all_normals[tri[k]]);
        if (si.texture) {
          fd.uvs[k] = si.uvs[tri[k] - si.vert_base];
        }
      }
      result.faces.push_back(fd);
    }
  }

  return result;
}

tf2::Transform urdfPoseToTf2(const urdf::Pose & p)
{
  return tf2::Transform(
    tf2::Quaternion(p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w),
    tf2::Vector3(p.position.x, p.position.y, p.position.z));
}

/// Adds the visuals of @p link, at @p root_T_link, to @p out.
void addLinkGeometry(
  const urdf::LinkConstSharedPtr & link, const std::string & link_name,
  const tf2::Transform & root_T_link,
  std::vector<RobotModelPlugin::LinkGeometry> & out)
{
  const size_t num_vis = link->visual_array.size();
  size_t vis_idx = 0;
  for (const auto & vis : link->visual_array) {
    if (!vis || !vis->geometry) {
      ++vis_idx;
      continue;
    }

    const tf2::Transform root_T_vis = root_T_link * urdfPoseToTf2(vis->origin);

    RobotModelPlugin::LinkGeometry geom;
    geom.name = (num_vis > 1) ?
      link_name + " [" + std::to_string(vis_idx) + "]" :
      link_name;
    ++vis_idx;
    if (vis->material && vis->material->color.a > 0.0f) {
      const auto & c = vis->material->color;
      geom.color = QColor::fromRgbF(
        static_cast<float>(c.r), static_cast<float>(c.g),
        static_cast<float>(c.b), static_cast<float>(c.a));
    }

    // Push a world-space triangle as a mesh face, noting whether its
    // projected normal faces up (the top-down view draws only those).
    using Geometry = RobotModelPlugin::LinkGeometry;
    auto pushFace =
      [](Geometry & g, const tf2::Vector3 & v0, const tf2::Vector3 & v1, const tf2::Vector3 & v2) {
        const double nz = (v1.x() - v0.x()) * (v2.y() - v0.y()) -
          (v1.y() - v0.y()) * (v2.x() - v0.x());
        const tf2::Vector3 n = (v1 - v0).cross(v2 - v0);
        const double len = n.length();
        const float brt = (len > 1e-10) ?
          0.35f + 0.65f * static_cast<float>(std::max(0.0, n.z() / len)) :
          0.35f;
        Geometry::MeshFace mf;
        mf.verts = {v0, v1, v2};
        mf.brightness = {brt, brt, brt};
        mf.faces_up = nz > 0.0;
        mf.color = g.color;
        g.mesh_faces.push_back(mf);
      };

    switch (vis->geometry->type) {
      case urdf::Geometry::BOX: {
          const auto * box = static_cast<const urdf::Box *>(vis->geometry.get());
          const double hx = box->dim.x / 2.0;
          const double hy = box->dim.y / 2.0;
          const double hz = box->dim.z / 2.0;
          // 6 faces as quads (CCW winding from outside), each split into 2 triangles.
          const std::array<std::array<tf2::Vector3, 4>, 6> faces = {{
            // +Z
            {{tf2::Vector3(hx, hy, hz), tf2::Vector3(-hx, hy, hz), tf2::Vector3(-hx, -hy, hz),
              tf2::Vector3(hx, -hy, hz)}},
            // -Z
            {{tf2::Vector3(hx, hy, -hz), tf2::Vector3(hx, -hy, -hz), tf2::Vector3(-hx, -hy, -hz),
              tf2::Vector3(-hx, hy, -hz)}},
            // +X
            {{tf2::Vector3(hx, hy, hz), tf2::Vector3(hx, -hy, hz), tf2::Vector3(hx, -hy, -hz),
              tf2::Vector3(hx, hy, -hz)}},
            // -X
            {{tf2::Vector3(-hx, -hy, hz), tf2::Vector3(-hx, hy, hz), tf2::Vector3(-hx, hy, -hz),
              tf2::Vector3(-hx, -hy, -hz)}},
            // +Y
            {{tf2::Vector3(-hx, hy, hz), tf2::Vector3(hx, hy, hz), tf2::Vector3(hx, hy, -hz),
              tf2::Vector3(-hx, hy, -hz)}},
            // -Y
            {{tf2::Vector3(hx, -hy, hz), tf2::Vector3(-hx, -hy, hz), tf2::Vector3(-hx, -hy, -hz),
              tf2::Vector3(hx, -hy, -hz)}},
          }};
          for (const auto & f : faces) {
            const tf2::Vector3 a = root_T_vis * f[0];
            const tf2::Vector3 b = root_T_vis * f[1];
            const tf2::Vector3 c = root_T_vis * f[2];
            const tf2::Vector3 d = root_T_vis * f[3];
            pushFace(geom, a, b, c);
            pushFace(geom, a, c, d);
          }
          if (!geom.mesh_faces.empty()) {out.push_back(geom);}
          break;
        }
      case urdf::Geometry::CYLINDER: {
          const auto * cyl = static_cast<const urdf::Cylinder *>(vis->geometry.get());
          const double r = cyl->radius;
          const double hzc = cyl->length / 2.0;
          constexpr int kCylSides = 24;
          const tf2::Vector3 top_c = root_T_vis * tf2::Vector3(0.0, 0.0, hzc);
          const tf2::Vector3 bot_c = root_T_vis * tf2::Vector3(0.0, 0.0, -hzc);
          for (int i = 0; i < kCylSides; ++i) {
            const double a0 = 2.0 * M_PI * i / kCylSides;
            const double a1 = 2.0 * M_PI * (i + 1) / kCylSides;
            const tf2::Vector3 t0 = root_T_vis * tf2::Vector3(
              r * std::cos(a0), r * std::sin(
                a0), hzc);
            const tf2::Vector3 t1 = root_T_vis * tf2::Vector3(
              r * std::cos(a1), r * std::sin(
                a1), hzc);
            const tf2::Vector3 b0 = root_T_vis * tf2::Vector3(
              r * std::cos(a0), r * std::sin(
                a0), -hzc);
            const tf2::Vector3 b1 = root_T_vis * tf2::Vector3(
              r * std::cos(a1), r * std::sin(
                a1), -hzc);
            pushFace(geom, top_c, t0, t1);  // top cap
            pushFace(geom, bot_c, b1, b0);  // bottom cap (reversed winding)
            pushFace(geom, t1, t0, b0);   // side quad tri 1 (CCW from outside)
            pushFace(geom, t1, b0, b1);   // side quad tri 2
          }
          if (!geom.mesh_faces.empty()) {out.push_back(geom);}
          break;
        }
      case urdf::Geometry::SPHERE: {
          const auto * sph = static_cast<const urdf::Sphere *>(vis->geometry.get());
          const double r = sph->radius;
          // Icosphere: subdivide an icosahedron 3× for uniform triangle coverage.
          const double phi = (1.0 + std::sqrt(5.0)) / 2.0;
          const double sn = 1.0 / std::sqrt(1.0 + phi * phi);
          const double sp = phi * sn;
          using V3 = std::array<double, 3>;
          const V3 ico[12] = {
            {-sn, sp, 0.0}, {sn, sp, 0.0}, {-sn, -sp, 0.0}, {sn, -sp, 0.0},
            {0.0, -sn, sp}, {0.0, sn, sp}, {0.0, -sn, -sp}, {0.0, sn, -sp},
            {sp, 0.0, -sn}, {sp, 0.0, sn}, {-sp, 0.0, -sn}, {-sp, 0.0, sn},
          };
          using Tri = std::array<V3, 3>;
          std::vector<Tri> ico_tris = {
            {ico[0], ico[11], ico[5]}, {ico[0], ico[5], ico[1]},
            {ico[0], ico[1], ico[7]}, {ico[0], ico[7], ico[10]},
            {ico[0], ico[10], ico[11]}, {ico[1], ico[5], ico[9]},
            {ico[5], ico[11], ico[4]}, {ico[11], ico[10], ico[2]},
            {ico[10], ico[7], ico[6]}, {ico[7], ico[1], ico[8]},
            {ico[3], ico[9], ico[4]}, {ico[3], ico[4], ico[2]},
            {ico[3], ico[2], ico[6]}, {ico[3], ico[6], ico[8]},
            {ico[3], ico[8], ico[9]}, {ico[4], ico[9], ico[5]},
            {ico[2], ico[4], ico[11]}, {ico[6], ico[2], ico[10]},
            {ico[8], ico[6], ico[7]}, {ico[9], ico[8], ico[1]},
          };
          auto sph_mid = [](const V3 & a, const V3 & b) -> V3 {
              const double x = a[0] + b[0], y = a[1] + b[1], z = a[2] + b[2];
              const double m = std::sqrt(x * x + y * y + z * z);
              return {x / m, y / m, z / m};
            };
          for (int s = 0; s < 3; ++s) {
            std::vector<Tri> sub;
            sub.reserve(ico_tris.size() * 4);
            for (const auto & t : ico_tris) {
              const V3 m01 = sph_mid(t[0], t[1]);
              const V3 m12 = sph_mid(t[1], t[2]);
              const V3 m20 = sph_mid(t[2], t[0]);
              sub.push_back({t[0], m01, m20});
              sub.push_back({t[1], m12, m01});
              sub.push_back({t[2], m20, m12});
              sub.push_back({m01, m12, m20});
            }
            ico_tris = std::move(sub);
          }
          for (const auto & t : ico_tris) {
            pushFace(
              geom,
              root_T_vis * tf2::Vector3(r * t[0][0], r * t[0][1], r * t[0][2]),
              root_T_vis * tf2::Vector3(r * t[1][0], r * t[1][1], r * t[1][2]),
              root_T_vis * tf2::Vector3(r * t[2][0], r * t[2][1], r * t[2][2]));
          }
          if (!geom.mesh_faces.empty()) {out.push_back(geom);}
          break;
        }
      case urdf::Geometry::MESH: {
          const auto * mesh_geom =
            static_cast<const urdf::Mesh *>(vis->geometry.get());
          auto loaded = loadMesh(mesh_geom->filename, mesh_geom->scale, root_T_vis);
          if (!loaded.faces.empty()) {
            geom.textures = std::move(loaded.textures);
            for (auto & fd : loaded.faces) {
              RobotModelPlugin::LinkGeometry::MeshFace mf;
              mf.verts = fd.verts;
              mf.brightness = fd.brightness;
              mf.texture = fd.texture;
              mf.faces_up = fd.faces_up;
              mf.uvs = fd.uvs;
              mf.color = geom.color.isValid() ? geom.color : fd.color;
              geom.mesh_faces.push_back(mf);
            }
            out.push_back(geom);
          }
          break;
        }
      default:
        RCLCPP_WARN(
          rclcpp::get_logger("robot_model_plugin"),
          "Link '%s': unsupported geometry type %d, will not be rendered.",
          link_name.c_str(), static_cast<int>(vis->geometry->type));
        break;
    }
  }
}

/// Adds the visuals of @p root_name's link and every link below it to @p out,
/// parents before children.
void traverseLink(
  const urdf::Model & model, const std::string & root_name,
  const tf2::Transform & root_T_root,
  std::vector<RobotModelPlugin::LinkGeometry> & out)
{
  // With a stack rather than recursion: a chain of a few thousand links used
  // to overflow the call stack.
  std::vector<std::pair<std::string, tf2::Transform>> pending{{root_name, root_T_root}};
  // urdf accepts a joint that makes a link its own child, or its ancestor's
  // parent.  Each link is added once, or such a cycle would be walked
  // forever, adding its links' geometry until memory ran out.
  std::unordered_set<std::string> visited;
  while (!pending.empty()) {
    const auto [link_name, root_T_link] = pending.back();
    pending.pop_back();
    const auto link = model.getLink(link_name);
    if (!link || !visited.insert(link_name).second) {
      continue;
    }
    addLinkGeometry(link, link_name, root_T_link, out);

    // Reversed, so the first child comes off the stack first, as it did when
    // this recursed.
    for (auto joint = link->child_joints.rbegin(); joint != link->child_joints.rend(); ++joint) {
      if (*joint) {
        pending.emplace_back(
          (*joint)->child_link_name,
          root_T_link * urdfPoseToTf2((*joint)->parent_to_joint_origin_transform));
      }
    }
  }
}

/// Describes why the joints of URDF @p robot don't form a tree, or returns
/// an empty string if they do.
///
/// urdf accepts joints that don't form a tree, such as one that makes a link
/// its own child.  It links a cycle like that with shared pointers that never
/// free it, and walking the model's links went around it forever.
std::string JointCycle(const tinyxml2::XMLElement & robot)
{
  std::unordered_map<std::string, std::string> parents;
  for (const tinyxml2::XMLElement * joint = robot.FirstChildElement("joint"); joint;
    joint = joint->NextSiblingElement("joint"))
  {
    const tinyxml2::XMLElement * parent = joint->FirstChildElement("parent");
    const tinyxml2::XMLElement * child = joint->FirstChildElement("child");
    const char * parent_link = parent ? parent->Attribute("link") : nullptr;
    const char * child_link = child ? child->Attribute("link") : nullptr;
    if (!parent_link || !child_link) {
      continue;  // urdf reports these itself.
    }
    if (std::strcmp(parent_link, child_link) == 0) {
      return std::string("a joint makes \"") + child_link + "\" its own child";
    }
    if (!parents.emplace(child_link, parent_link).second) {
      return std::string("\"") + child_link + "\" is the child of more than one joint";
    }
  }
  // Every link has at most one parent now, so following parents from a link
  // either ends at a root or comes back around a cycle.  Each walk stops at a
  // link an earlier walk went through, so every link is followed once: a long
  // chain of links used to be followed from each of its links in turn.
  std::unordered_map<std::string, size_t> walk_of;
  size_t walk = 0;
  for (const auto & entry : parents) {
    ++walk;
    std::string link = entry.first;
    while (true) {
      const auto [seen, first_time] = walk_of.emplace(link, walk);
      if (!first_time) {
        if (seen->second == walk) {
          return "the joints make a cycle through \"" + link + "\"";
        }
        break;
      }
      const auto parent = parents.find(link);
      if (parent == parents.end()) {
        break;
      }
      link = parent->second;
    }
  }
  return "";
}

/// Uploads a URDF texture into the current context's share group, once.
void UploadTexture(const RobotModelPlugin::TextureData & texture)
{
  if (texture.gl_id != 0) {
    return;
  }
  GLuint tid = 0;
  glGenTextures(1, &tid);
  glBindTexture(GL_TEXTURE_2D, tid);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(
    GL_TEXTURE_2D, 0, GL_RGB, texture.width, texture.height,
    0, GL_RGB, GL_UNSIGNED_BYTE, texture.rgb_data.data());
  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  glBindTexture(GL_TEXTURE_2D, 0);
  texture.gl_id = static_cast<uint32_t>(tid);
}

uint8_t ColorByte(double value)
{
  return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
}

}  // namespace

RobotModelPlugin::Model25d RobotModelPlugin::BuildModel25d(
  const std::vector<LinkGeometry> & geoms)
{
  // One group of triangles per texture, plain colors first, so each is one
  // draw call.
  std::vector<std::pair<std::shared_ptr<TextureData>, std::vector<Vertex25d>>> groups;
  groups.emplace_back(nullptr, std::vector<Vertex25d>());
  auto group_for = [&groups](const std::shared_ptr<TextureData> & texture)
    -> std::vector<Vertex25d> & {
      for (auto & group : groups) {
        if (group.first == texture) {
          return group.second;
        }
      }
      groups.emplace_back(texture, std::vector<Vertex25d>());
      return groups.back().second;
    };

  Model25d model;
  bool any = false;
  const std::shared_ptr<TextureData> no_texture;
  for (const auto & geom : geoms) {
    // The same colors as the top-down view.
    const QColor fill = geom.color.isValid() ? geom.color : QColor(160, 160, 160);
    const QColor tint = geom.color.isValid() ? geom.color : QColor(255, 255, 255);
    for (const auto & mf : geom.mesh_faces) {
      const auto & texture = mf.texture ? geom.textures[*mf.texture] : no_texture;
      const QColor color = texture ? tint : (mf.color.isValid() ? mf.color : fill);
      std::vector<Vertex25d> & vertices = group_for(texture);
      for (int i = 0; i < 3; ++i) {
        const tf2::Vector3 & p = mf.verts[i];
        const double b = mf.brightness[i];
        Vertex25d vertex{};
        vertex.x = static_cast<float>(p.x());
        vertex.y = static_cast<float>(p.y());
        vertex.z = static_cast<float>(p.z());
        if (texture) {
          vertex.u = mf.uvs[i][0];
          vertex.v = mf.uvs[i][1];
        }
        vertex.rgba = {
          ColorByte(color.redF() * b), ColorByte(color.greenF() * b),
          ColorByte(color.blueF() * b), 255};
        vertices.push_back(vertex);

        model.min_z = any ? std::min(model.min_z, p.z()) : p.z();
        model.max_z = any ? std::max(model.max_z, p.z()) : p.z();
        model.radius = std::max(model.radius, p.length());
        any = true;
      }
    }
  }

  for (auto & group : groups) {
    if (group.second.empty()) {
      continue;
    }
    model.batches.push_back({group.first, model.vertices.size(), group.second.size()});
    model.vertices.insert(model.vertices.end(), group.second.begin(), group.second.end());
  }
  return model;
}

RobotModelPlugin::RobotModelPlugin()
: MapvizPlugin(), ui_(), config_widget_(new QWidget()), qos_(DescriptionQos())
{
  ui_.setupUi(config_widget_);

  mapviz::SetStatusLevel(ui_.status, mapviz::StatusLevel::Error);

  connect(
    ui_.source_combo, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &RobotModelPlugin::SourceChanged);
  connect(ui_.selecttopic, SIGNAL(clicked()), this, SLOT(SelectTopic()));
  connect(ui_.topic, SIGNAL(editingFinished()), this, SLOT(TopicEdited()));
  connect(ui_.browsefile, SIGNAL(clicked()), this, SLOT(BrowseFile()));
  connect(ui_.filepath, SIGNAL(editingFinished()), this, SLOT(FileEdited()));
  connect(ui_.render_25d, &QCheckBox::toggled, this, &RobotModelPlugin::Render25dToggled);
}

void RobotModelPlugin::Render25dToggled()
{
  // Draw() switches between the top-down image and 2.5D.
  if (canvas_) {
    canvas_->update();
  }
}

bool RobotModelPlugin::Initialize(QOpenGLWidget * canvas)
{
  canvas_ = canvas;
  initialized_ = true;
  main_gl_context_ = canvas->context();
  offscreen_surface_ = new QOffscreenSurface();
  offscreen_surface_->setFormat(main_gl_context_->format());
  offscreen_surface_->create();
  DrawIcon();
  return true;
}

RobotModelPlugin::~RobotModelPlugin()
{
  // Shutdown() joins it too, but a display can be destroyed without being
  // shut down, and destroying a joinable std::thread calls std::terminate().
  if (bake_thread_.joinable()) {bake_thread_.join();}
}

void RobotModelPlugin::Shutdown()
{
  if (bake_thread_.joinable()) {bake_thread_.join();}
  // Removing a display shuts it down outside of drawing, so make the
  // canvas's context current, or nothing GL is freed.
  if (canvas_ && main_gl_context_) {
    canvas_->makeCurrent();
    if (display_texture_) {
      glDeleteTextures(1, &display_texture_);
      display_texture_ = 0;
    }
    {
      std::lock_guard<std::mutex> lk(bake_result_mutex_);
      if (pending_bake_.texture) {
        glDeleteTextures(1, &pending_bake_.texture);
        pending_bake_.texture = 0;
      }
    }
    {
      std::lock_guard<std::mutex> lock(geometry_mutex_);
      RetireTextures();
    }
    FreeRetiredTextures();
    buffer_25d_.destroy();
    canvas_->doneCurrent();
  }
  delete offscreen_surface_;
  offscreen_surface_ = nullptr;
}

QWidget * RobotModelPlugin::GetConfigWidget(QWidget * parent)
{
  config_widget_->setParent(parent);
  return config_widget_;
}

void RobotModelPlugin::DrawIcon()
{
  if (!icon_) {
    return;
  }
  QPixmap icon = mapviz::IconWidget::CreatePixmap();
  QPainter painter(&icon);
  painter.setRenderHint(QPainter::Antialiasing, true);

  const QColor color(30, 144, 255);
  painter.setBrush(color);
  painter.setPen(QPen(color.darker(150), 1));

  // top-down vehicle: rectangle body + triangular nose pointing up
  painter.drawRect(4, 6, 8, 7);
  QPolygon nose;
  nose << QPoint(8, 2) << QPoint(4, 7) << QPoint(12, 7);
  painter.drawPolygon(nose);

  icon_->SetPixmap(icon);
}

void RobotModelPlugin::SelectTopic()
{
  auto [topic, qos] = SelectTopicDialog::selectTopic(
    TopicSource(), "std_msgs/msg/String", qos_);
  if (!topic.empty()) {
    connectCallback(topic, qos);
  }
}

void RobotModelPlugin::SourceChanged(int index)
{
  ui_.source_stack->setCurrentIndex(index);
  description_sub_.reset();
  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    RetireTextures();
    geometries_.clear();
    drawn_quad_valid_ = false;
    urdf_dirty_ = true;
    model_25d_dirty_ = true;
    has_description_ = false;
  }
  topic_ = "";
  file_path_ = "";
  PrintWarning(index == 0 ? "No topic" : "No file selected");

  // Load what the new source's field shows, if anything.
  if (index == 0) {
    TopicEdited();
  } else {
    FileEdited();
  }
}

void RobotModelPlugin::BrowseFile()
{
  const QString filename = QFileDialog::getOpenFileName(
    config_widget_, "Open URDF File",
    QString::fromStdString(file_path_),
    "URDF Files (*.urdf *.xml);;All Files (*)");
  if (!filename.isEmpty()) {
    ui_.filepath->setText(filename);
    FileEdited();
  }
}

void RobotModelPlugin::FileEdited()
{
  const std::string path = ui_.filepath->text().trimmed().toStdString();
  if (path == file_path_) {
    return;
  }
  file_path_ = path;
  if (file_path_.empty()) {
    PrintWarning("No file selected");
    return;
  }
  if (std::filesystem::path(file_path_).extension() == ".xacro") {
    const std::string out =
      std::filesystem::path(file_path_).replace_extension("").string();
    PrintError("Cannot load .xacro files directly");
    RCLCPP_ERROR(
      rclcpp::get_logger("robot_model_plugin"),
      "Run: xacro %s > %s", file_path_.c_str(), out.c_str());
    return;
  }
  std::ifstream ifs(file_path_);
  if (!ifs) {
    PrintError("Cannot open file: " + file_path_);
    return;
  }
  const std::string xml(std::istreambuf_iterator<char>(ifs),
    std::istreambuf_iterator<char>{});
  parseUrdf(xml);
}

rmw_qos_profile_t RobotModelPlugin::DescriptionQos()
{
  rmw_qos_profile_t qos = rmw_qos_profile_default;
  qos.depth = 1;
  qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  return qos;
}

void RobotModelPlugin::TopicEdited()
{
  connectCallback(ui_.topic->text().trimmed().toStdString(), qos_);
}

void RobotModelPlugin::connectCallback(const std::string & topic, const rmw_qos_profile_t & qos)
{
  ui_.topic->setText(QString::fromStdString(topic));
  if (ui_.source_combo->currentIndex() != 0) {
    return;
  }
  if (topic == topic_ && qosEqual(qos, qos_)) {
    return;
  }
  topic_ = topic;
  qos_ = qos;

  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    RetireTextures();
    geometries_.clear();
    drawn_quad_valid_ = false;
    urdf_dirty_ = true;
    model_25d_dirty_ = true;
    has_description_ = false;
  }

  description_sub_.reset();

  if (topic_.empty()) {
    PrintWarning("No topic");
    return;
  }

  // Subscribe() delivers each message to handleDescription() on the GUI
  // thread.
  Subscribe<std_msgs::msg::String>(
    topic_, qos_, description_sub_,
    [this](std_msgs::msg::String::ConstSharedPtr msg) {
      handleDescription(msg);
    });
  PrintWarning("Waiting for description on " + topic_);
}

void RobotModelPlugin::handleDescription(
  const std_msgs::msg::String::ConstSharedPtr description)
{
  parseUrdf(description->data);
}

void RobotModelPlugin::parseUrdf(const std::string & xml)
{
  {
    // urdf::Model::initString() crashes on XML with no element in it, such as
    // only a comment: urdf's parser plugin uses the root element unchecked.
    tinyxml2::XMLDocument document;
    if (document.Parse(xml.c_str()) == tinyxml2::XML_SUCCESS) {
      const tinyxml2::XMLElement * robot = document.RootElement();
      if (!robot) {
        PrintError("Failed to parse URDF: it has no elements");
        return;
      }
      const std::string cycle = JointCycle(*robot);
      if (!cycle.empty()) {
        PrintError("Failed to parse URDF: " + cycle);
        return;
      }
    }
  }

  urdf::Model model;
  if (!model.initString(xml)) {
    PrintError("Failed to parse URDF");
    return;
  }

  // Always use the URDF's declared root link as the TF source frame.
  if (!model.root_link_) {
    PrintError("URDF has no root link");
    return;
  }
  const std::string root = model.root_link_->name;

  std::vector<LinkGeometry> new_geometries;
  traverseLink(model, root, tf2::Transform::getIdentity(), new_geometries);

  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    RetireTextures();
    geometries_ = std::move(new_geometries);
    drawn_quad_valid_ = false;
    urdf_dirty_ = true;
    model_25d_dirty_ = true;
    has_description_ = !geometries_.empty();
    source_frame_ = root;
    root_link_ = root;
  }

  if (has_description_) {
    PrintInfo(
      "OK — " + std::to_string(geometries_.size()) +
      " shapes from \"" + root + "\"");
  } else {
    PrintWarning("Parsed URDF but no box/cylinder/sphere geometry found");
  }
}

void RobotModelPlugin::Transform()
{
  std::lock_guard<std::mutex> lock(geometry_mutex_);

  root_transform_valid_ = false;
  if (!has_description_) {
    drawn_quad_valid_ = false;
    return;
  }

  swri_transform_util::Transform transform;
  const rclcpp::Time stamp(0, 0, RCL_ROS_TIME);  // latest available TF
  if (!GetTransform(source_frame_, stamp, transform)) {
    drawn_quad_valid_ = false;
    PrintError("No TF for \"" + source_frame_ + "\"");
    return;
  }
  root_transform_ = transform.GetTF();
  root_transform_valid_ = true;

  if (display_texture_ == 0) {
    drawn_quad_valid_ = false;
    return;
  }

  // Transform the four bounding box corners from root_link frame to map frame.
  const tf2::Vector3 corners_local[4] = {
    {display_bbox_min_x_, display_bbox_min_y_, 0.0},
    {display_bbox_max_x_, display_bbox_min_y_, 0.0},
    {display_bbox_max_x_, display_bbox_max_y_, 0.0},
    {display_bbox_min_x_, display_bbox_max_y_, 0.0},
  };
  for (int i = 0; i < 4; ++i) {
    const tf2::Vector3 p = transform * corners_local[i];
    drawn_quad_corners_[i] = {p.x(), p.y()};
  }
  drawn_quad_valid_ = true;
}

void RobotModelPlugin::Draw(double x, double y, double scale)
{
  FreeRetiredTextures();

  // Only this thread starts a bake.  One that finishes during this frame is
  // dealt with on the next, so that its image is adopted before another starts.
  const bool baking = bake_in_progress_;

  // 2.5D uses the textures that a bake uploads, so it waits for the bake to
  // finish.  Until then the top-down image is drawn.
  if (ui_.render_25d->isChecked() && !baking) {
    FreeBakedImage();
    Draw25d(x, y, scale);
    return;
  }

  GLuint tex_id = 0;
  std::array<std::pair<double, double>, 4> quad;
  double alpha = 0.0;

  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    if (!has_description_) {return;}

    // Adopt pending bake if one is ready.
    {
      std::lock_guard<std::mutex> lk(bake_result_mutex_);
      if (pending_bake_.ready) {
        if (display_texture_) {glDeleteTextures(1, &display_texture_);}
        display_texture_ = pending_bake_.texture;
        display_bbox_min_x_ = pending_bake_.bbox_min_x;
        display_bbox_max_x_ = pending_bake_.bbox_max_x;
        display_bbox_min_y_ = pending_bake_.bbox_min_y;
        display_bbox_max_y_ = pending_bake_.bbox_max_y;
        baked_scale_ = pending_bake_.baked_scale;
        baked_offscreen_ = pending_bake_.was_offscreen;
        baked_at_cap_ = pending_bake_.was_at_cap;
        pending_bake_ = BakeResult{};
      }
    }

    // Trigger a background bake if the URDF changed or zoom shifted significantly.
    if (!baking) {
      // When already at the texture cap, zooming in further won't produce a
      // larger texture, suppress those rebakes. Still rebake on zoom-out (ratio
      // > 1.5) since that means we're wasting memory on an oversized texture.
      const bool zoom_changed = baked_scale_ > 0.0 &&
        (scale / baked_scale_ > 1.5 ||
        (!baked_at_cap_ && scale / baked_scale_ < 1.0 / 1.5));

      // Check if the quad is entirely off-screen.
      bool off_screen = false;
      if (drawn_quad_valid_) {
        const double vp_half_w = canvas_->width() / 2.0 * scale;
        const double vp_half_h = canvas_->height() / 2.0 * scale;
        double q_min_x = drawn_quad_corners_[0].first, q_max_x = q_min_x;
        double q_min_y = drawn_quad_corners_[0].second, q_max_y = q_min_y;
        for (int i = 1; i < 4; ++i) {
          q_min_x = std::min(q_min_x, drawn_quad_corners_[i].first);
          q_max_x = std::max(q_max_x, drawn_quad_corners_[i].first);
          q_min_y = std::min(q_min_y, drawn_quad_corners_[i].second);
          q_max_y = std::max(q_max_y, drawn_quad_corners_[i].second);
        }
        off_screen = (q_max_x<x - vp_half_w || q_min_x> x + vp_half_w ||
          q_max_y<y - vp_half_h || q_min_y> y + vp_half_h);
      }

      // Fire on both off→on and on→off transitions:
      // - on to off: bake a thumbnail to free memory
      // - off to on: bake full-res (zoom_changed may not fire if only panning)
      const bool screen_state_changed = off_screen != baked_offscreen_;
      if (urdf_dirty_.exchange(false) || (zoom_changed && !off_screen) ||
        screen_state_changed)
      {
        if (bake_thread_.joinable()) {bake_thread_.join();}
        bake_in_progress_ = true;
        // Off-screen: bake a thumbnail so the texture stays resident,
        // but uses minimal memory. Scrolling back in triggers a full-res rebake.
        constexpr int kOffScreenMaxDim = 170;
        const int canvas_max_dim = off_screen ?
          kOffScreenMaxDim :
          std::max(canvas_->width(), canvas_->height());
        auto geoms_copy = geometries_;
        bake_thread_ = std::thread(
          [this, geoms = std::move(geoms_copy), scale, canvas_max_dim, off_screen]() {
            rebakeRaster(geoms, scale, canvas_max_dim, off_screen);
          });
      }
    }

    if (display_texture_ == 0 || !drawn_quad_valid_) {return;}

    tex_id = display_texture_;
    quad = drawn_quad_corners_;
    alpha = ui_.alpha->value();
  }

  glPushAttrib(GL_ENABLE_BIT | GL_CURRENT_BIT | GL_TEXTURE_BIT);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glEnable(GL_TEXTURE_2D);
  glBindTexture(GL_TEXTURE_2D, tex_id);
  glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
  glColor4f(1.0f, 1.0f, 1.0f, static_cast<float>(alpha));

  // UV (0,0) = bottom-left of FBO = corners_local[0] = (bbox_min_x, bbox_min_y)
  glBegin(GL_TRIANGLE_FAN);
  glTexCoord2f(0.0f, 0.0f); glVertex2d(quad[0].first, quad[0].second);
  glTexCoord2f(1.0f, 0.0f); glVertex2d(quad[1].first, quad[1].second);
  glTexCoord2f(1.0f, 1.0f); glVertex2d(quad[2].first, quad[2].second);
  glTexCoord2f(0.0f, 1.0f); glVertex2d(quad[3].first, quad[3].second);
  glEnd();

  glBindTexture(GL_TEXTURE_2D, 0);
  glPopAttrib();
  PrintInfo("OK");
}

void RobotModelPlugin::RetireTextures()
{
  // A bake still running may not have uploaded its textures yet, so keep them
  // all.  Otherwise leave out those that never were, which would pile up while
  // the display is hidden.
  const bool baking = bake_in_progress_;
  for (const auto & geom : geometries_) {
    for (const auto & texture : geom.textures) {
      if (baking || texture->gl_id != 0) {
        retired_textures_.push_back(texture);
      }
    }
  }
}

void RobotModelPlugin::FreeRetiredTextures()
{
  // A bake still running may be uploading them or drawing with them.
  if (bake_in_progress_) {
    return;
  }
  std::vector<std::shared_ptr<TextureData>> textures;
  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    textures.swap(retired_textures_);
  }
  for (const auto & texture : textures) {
    if (texture->gl_id != 0) {
      glDeleteTextures(1, &texture->gl_id);
      texture->gl_id = 0;
    }
  }
}

void RobotModelPlugin::FreeBakedImage()
{
  // Already freed: nothing has baked since (only Draw() starts bakes).
  if (!bake_thread_.joinable() && display_texture_ == 0 && urdf_dirty_) {
    return;
  }
  if (bake_thread_.joinable()) {bake_thread_.join();}
  {
    std::lock_guard<std::mutex> lk(bake_result_mutex_);
    if (pending_bake_.texture) {
      glDeleteTextures(1, &pending_bake_.texture);
    }
    pending_bake_ = BakeResult{};
  }
  std::lock_guard<std::mutex> lock(geometry_mutex_);
  if (display_texture_) {
    glDeleteTextures(1, &display_texture_);
    display_texture_ = 0;
    drawn_quad_valid_ = false;
  }
  // Bake again if 2.5D is turned off.
  urdf_dirty_ = true;
  baked_scale_ = 0.0;
}

void RobotModelPlugin::Draw25d(double x, double y, double scale)
{
  tf2::Transform transform;
  {
    std::lock_guard<std::mutex> lock(geometry_mutex_);
    if (!has_description_) {return;}
    if (model_25d_dirty_) {
      model_25d_ = BuildModel25d(geometries_);
      model_25d_dirty_ = false;
      upload_25d_ = true;
    }
    if (!root_transform_valid_) {return;}
    transform = root_transform_;
  }
  if (model_25d_.vertices.empty()) {return;}

  // Fully transparent: drawing only its depth would hide what is drawn later.
  const double alpha = ui_.alpha->value();
  if (alpha <= 0.0) {
    PrintInfo("OK");
    return;
  }

  const auto * map_canvas = dynamic_cast<const mapviz::MapCanvas *>(canvas_);
  const double lean = map_canvas ? map_canvas->Lean() : mapviz::DEFAULT_LEAN;

  // Skip a model that is out of view, allowing for how far it leans.
  const double view_reach = std::hypot(canvas_->width(), canvas_->height()) / 2.0 * scale;
  const double model_reach =
    model_25d_.radius + lean * (model_25d_.max_z - model_25d_.min_z);
  if (std::hypot(transform.getOrigin().x() - x, transform.getOrigin().y() - y) >
    view_reach + model_reach)
  {
    PrintInfo("OK");
    return;
  }

  tf2::Vector3 up;
  if (!mapviz::CurrentScreenUp(&up)) {return;}
  GLdouble lean_matrix[16];
  mapviz::LeanMatrix(up, lean, lean_matrix);

  for (const auto & batch : model_25d_.batches) {
    if (batch.texture) {
      UploadTexture(*batch.texture);
    }
  }
  if (!buffer_25d_.isCreated()) {
    buffer_25d_.create();
    buffer_25d_.setUsagePattern(QOpenGLBuffer::StaticDraw);
    upload_25d_ = true;
  }
  buffer_25d_.bind();
  if (upload_25d_) {
    buffer_25d_.allocate(
      model_25d_.vertices.data(),
      static_cast<int>(model_25d_.vertices.size() * sizeof(Vertex25d)));
    upload_25d_ = false;
  }

  // The root link's place on the ground and its turn.  Its height in the
  // target frame is left out, and the model's lowest point, in the root-link
  // frame, is put on the ground, so heights are from the robot's own base.
  const tf2::Matrix3x3 & basis = transform.getBasis();
  const GLdouble rotation[16] = {
    basis[0][0], basis[1][0], basis[2][0], 0.0,
    basis[0][1], basis[1][1], basis[2][1], 0.0,
    basis[0][2], basis[1][2], basis[2][2], 0.0,
    0.0, 0.0, 0.0, 1.0};

  glPushAttrib(
    GL_COLOR_BUFFER_BIT | GL_CURRENT_BIT | GL_DEPTH_BUFFER_BIT | GL_ENABLE_BIT |
    GL_TEXTURE_BIT);
  glPushClientAttrib(GL_CLIENT_VERTEX_ARRAY_BIT);
  glMatrixMode(GL_MODELVIEW);
  glPushMatrix();
  glMultMatrixd(lean_matrix);
  glTranslated(transform.getOrigin().x(), transform.getOrigin().y(), 0.0);
  glMultMatrixd(rotation);
  glTranslated(0.0, 0.0, -model_25d_.min_z);

  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  glDepthMask(GL_TRUE);
  glEnableClientState(GL_VERTEX_ARRAY);
  glEnableClientState(GL_COLOR_ARRAY);
  const GLsizei stride = sizeof(Vertex25d);
  glVertexPointer(3, GL_FLOAT, stride, reinterpret_cast<const void *>(offsetof(Vertex25d, x)));
  glTexCoordPointer(2, GL_FLOAT, stride, reinterpret_cast<const void *>(offsetof(Vertex25d, u)));
  glColorPointer(
    4, GL_UNSIGNED_BYTE, stride, reinterpret_cast<const void *>(offsetof(Vertex25d, rgba)));

  if (alpha < 1.0) {
    // Lay down the depth of the top surface first, so that only it is
    // blended over the map, not the faces under it as well.
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(model_25d_.vertices.size()));
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glEnable(GL_BLEND);
    QOpenGLContext::currentContext()->functions()->glBlendColor(
      0.0f, 0.0f, 0.0f, static_cast<float>(alpha));
    glBlendFunc(GL_CONSTANT_ALPHA, GL_ONE_MINUS_CONSTANT_ALPHA);
  } else {
    glDisable(GL_BLEND);
  }

  for (const auto & batch : model_25d_.batches) {
    if (batch.texture) {
      glEnable(GL_TEXTURE_2D);
      glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
      glBindTexture(GL_TEXTURE_2D, batch.texture->gl_id);
      glEnableClientState(GL_TEXTURE_COORD_ARRAY);
    } else {
      glDisable(GL_TEXTURE_2D);
      glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    }
    glDrawArrays(
      GL_TRIANGLES, static_cast<GLint>(batch.first), static_cast<GLsizei>(batch.count));
  }
  glBindTexture(GL_TEXTURE_2D, 0);

  glPopMatrix();
  glPopClientAttrib();
  glPopAttrib();
  buffer_25d_.release();
  PrintInfo("OK");
}

namespace
{
/// @p pixels as an int from 1 to @p max_pixels.  Converting a double that
/// doesn't fit, or NaN, to int is undefined, so clamp it first.
int ClampPixels(double pixels, int max_pixels)
{
  if (std::isnan(pixels)) {
    return 1;
  }
  return static_cast<int>(std::clamp(pixels, 1.0, static_cast<double>(std::max(1, max_pixels))));
}
}  // namespace

std::pair<int, int> RobotModelPlugin::BakeTextureSize(
  double width, double height, double scale, int max_size)
{
  // A model of huge, infinite or NaN extent, as a URDF can describe, used to
  // overflow the conversions to int.
  const int longer = ClampPixels(std::max(width, height) / scale * 1.5, max_size);
  // Equal sides are square even when they are infinite, where the ratio is NaN.
  if (width == height) {
    return {longer, longer};
  }
  if (width > height) {
    return {longer, ClampPixels(longer * height / width, longer)};
  }
  return {ClampPixels(longer * width / height, longer), longer};
}

void RobotModelPlugin::rebakeRaster(
  const std::vector<LinkGeometry> & geoms, double scale, int canvas_max_dim,
  bool off_screen)
{
  // Create a background GL context that shares textures with the main context.
  QOpenGLContext bg_ctx;
  bg_ctx.setShareContext(main_gl_context_);
  bg_ctx.setFormat(main_gl_context_->format());
  if (!bg_ctx.create() || !bg_ctx.makeCurrent(offscreen_surface_)) {
    RCLCPP_ERROR(
      rclcpp::get_logger("robot_model_plugin"),
      "Background GL context setup failed");
    bake_in_progress_ = false;
    return;
  }
  QOpenGLFunctions * gf = bg_ctx.functions();

  // Compute XY bounding box of all faces in root_link frame.
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double min_y = std::numeric_limits<double>::max();
  double max_y = std::numeric_limits<double>::lowest();
  for (const auto & geom : geoms) {
    for (const auto & mf : geom.mesh_faces) {
      if (!mf.faces_up) {continue;}
      for (const auto & v : mf.verts) {
        min_x = std::min(min_x, v.x());
        max_x = std::max(max_x, v.x());
        min_y = std::min(min_y, v.y());
        max_y = std::max(max_y, v.y());
      }
    }
  }
  if (min_x >= max_x || min_y >= max_y) {
    bg_ctx.doneCurrent();
    bake_in_progress_ = false;
    return;
  }

  // Small margin so geometry doesn't clip at the texture edge.
  const double mx = (max_x - min_x) * 0.02;
  const double my = (max_y - min_y) * 0.02;
  min_x -= mx; max_x += mx;
  min_y -= my; max_y += my;

  // Texture size: scale to current zoom, capped at 1.5× canvas max dimension.
  const double bb_w = max_x - min_x;
  const double bb_h = max_y - min_y;
  const int max_tex = static_cast<int>(1.5 * canvas_max_dim);
  const auto [tex_w, tex_h] = BakeTextureSize(bb_w, bb_h, scale, max_tex);

  const double mb = static_cast<double>(tex_w) * tex_h * 4 / (1024.0 * 1024.0);
  const std::string model_name = geoms.empty() ? "?" : geoms.front().name;
  RCLCPP_DEBUG(
    rclcpp::get_logger("robot_model_plugin"),
    "FBO baking [%s]: %d x %d px (%.2f MB) at scale %.4f m/px",
    model_name.c_str(), tex_w, tex_h, mb, scale);

  // Upload any pending DAE textures into the shared context.
  for (const auto & geom : geoms) {
    for (const auto & texture : geom.textures) {
      UploadTexture(*texture);
    }
  }

  // Create the output texture (shared — visible in the main context after glFinish).
  GLuint out_tex = 0;
  glGenTextures(1, &out_tex);
  glBindTexture(GL_TEXTURE_2D, out_tex);
  glTexImage2D(
    GL_TEXTURE_2D, 0, GL_RGBA, tex_w, tex_h, 0,
    GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glBindTexture(GL_TEXTURE_2D, 0);

  // Create a local FBO (not shared; only this context uses it).
  GLuint fbo = 0;
  gf->glGenFramebuffers(1, &fbo);
  gf->glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  gf->glFramebufferTexture2D(
    GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0,
    GL_TEXTURE_2D, out_tex, 0);
  if (gf->glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    RCLCPP_ERROR(rclcpp::get_logger("robot_model_plugin"), "BG FBO incomplete");
    gf->glBindFramebuffer(GL_FRAMEBUFFER, 0);
    gf->glDeleteFramebuffers(1, &fbo);
    glDeleteTextures(1, &out_tex);
    bg_ctx.doneCurrent();
    bake_in_progress_ = false;
    return;
  }

  glViewport(0, 0, tex_w, tex_h);
  glMatrixMode(GL_PROJECTION); glLoadIdentity();
  glOrtho(min_x, max_x, min_y, max_y, -1.0, 1.0);
  glMatrixMode(GL_MODELVIEW); glLoadIdentity();
  glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
  glClear(GL_COLOR_BUFFER_BIT);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Sort all faces back-to-front by root_link Z (painter's algorithm).
  struct AnyFace
  {
    const LinkGeometry::MeshFace * mf;
    QColor fill;
    GLuint tex_id;
    QColor tint;
    double avg_z;
  };
  std::vector<AnyFace> all_faces;
  for (const auto & geom : geoms) {
    const QColor fill = geom.color.isValid() ? geom.color : QColor(160, 160, 160);
    const QColor tint = geom.color.isValid() ? geom.color : QColor(255, 255, 255);
    for (const auto & mf : geom.mesh_faces) {
      if (!mf.faces_up) {continue;}
      const double avg_z = (mf.verts[0].z() + mf.verts[1].z() + mf.verts[2].z()) / 3.0;
      const GLuint tex_id = mf.texture ? geom.textures[*mf.texture]->gl_id : 0u;
      all_faces.push_back({&mf, fill, tex_id, tint, avg_z});
    }
  }
  std::sort(
    all_faces.begin(), all_faces.end(),
    [](const AnyFace & a, const AnyFace & b) {return a.avg_z < b.avg_z;});

  // Render sorted faces; batch consecutive solid-color faces for efficiency.
  bool in_solid_batch = false;
  GLuint current_tex = 0;
  for (const auto & af : all_faces) {
    if (af.tex_id != 0) {
      if (in_solid_batch) {glEnd(); in_solid_batch = false;}
      if (af.tex_id != current_tex) {
        current_tex = af.tex_id;
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
        glBindTexture(GL_TEXTURE_2D, current_tex);
      }
      glBegin(GL_TRIANGLES);
      for (int i = 0; i < 3; ++i) {
        const float b = af.mf->brightness[i];
        glColor4f(af.tint.redF() * b, af.tint.greenF() * b, af.tint.blueF() * b, 1.0f);
        glTexCoord2f(af.mf->uvs[i][0], af.mf->uvs[i][1]);
        glVertex2d(af.mf->verts[i].x(), af.mf->verts[i].y());
      }
      glEnd();
    } else {
      if (current_tex != 0) {
        if (in_solid_batch) {glEnd(); in_solid_batch = false;}
        glDisable(GL_TEXTURE_2D);
        current_tex = 0;
      }
      if (!in_solid_batch) {glBegin(GL_TRIANGLES); in_solid_batch = true;}
      const QColor fc = af.mf->color.isValid() ? af.mf->color : af.fill;
      for (int i = 0; i < 3; ++i) {
        const float b = af.mf->brightness[i];
        glColor4f(fc.redF() * b, fc.greenF() * b, fc.blueF() * b, 1.0f);
        glVertex2d(af.mf->verts[i].x(), af.mf->verts[i].y());
      }
    }
  }
  if (in_solid_batch) {glEnd();}
  if (current_tex != 0) {glDisable(GL_TEXTURE_2D);}

  // Ensure all GPU work is visible to the main context before handing off.
  glFinish();
  gf->glBindFramebuffer(GL_FRAMEBUFFER, 0);
  gf->glDeleteFramebuffers(1, &fbo);
  bg_ctx.doneCurrent();

  // Hand the completed texture off to the main thread.
  BakeResult result;
  result.texture = out_tex;
  result.bbox_min_x = min_x; result.bbox_max_x = max_x;
  result.bbox_min_y = min_y; result.bbox_max_y = max_y;
  result.baked_scale = scale;
  result.was_offscreen = off_screen;
  result.was_at_cap = (std::max(tex_w, tex_h) == max_tex);
  result.ready = true;
  {
    std::lock_guard<std::mutex> lk(bake_result_mutex_);
    pending_bake_ = result;
  }
  bake_in_progress_ = false;
}

void RobotModelPlugin::PrintError(const std::string & message)
{
  PrintErrorHelper(ui_.status, message);
}

void RobotModelPlugin::PrintInfo(const std::string & message)
{
  PrintInfoHelper(ui_.status, message);
}

void RobotModelPlugin::PrintWarning(const std::string & message)
{
  PrintWarningHelper(ui_.status, message);
}

void RobotModelPlugin::LoadConfig(
  const YAML::Node & node,
  const std::string & /*path*/)
{
  if (const auto value = ReadSetting<double>(node, "alpha")) {
    ui_.alpha->setValue(*value);
  }
  ui_.render_25d->setChecked(ReadSetting<bool>(node, "render_25d").value_or(false));
  // Subscribe with the saved QoS, and resubscribe when only the QoS differs.
  rmw_qos_profile_t qos = qos_;
  LoadQosConfig(node, qos);
  // Both are saved, so load both, even though only one is used.
  if (const auto value = ReadSetting<std::string>(node, "topic")) {
    ui_.topic->setText(QString::fromStdString(*value));
  }
  if (const auto value = ReadSetting<std::string>(node, "file_path")) {
    ui_.filepath->setText(QString::fromStdString(*value));
  }
  // Only change the source now, since that loads what the fields show.
  const int source = ReadSetting<int>(node, "source_type").value_or(0);
  if (source != ui_.source_combo->currentIndex()) {
    qos_ = qos;
    ui_.source_combo->setCurrentIndex(source);  // fires SourceChanged
  }
  if (source == 0) {
    connectCallback(ui_.topic->text().trimmed().toStdString(), qos);
  } else {
    qos_ = qos;
    FileEdited();
  }
}

void RobotModelPlugin::SaveConfig(
  YAML::Emitter & emitter,
  const std::string & /*path*/)
{
  emitter << YAML::Key << "alpha" << YAML::Value << ui_.alpha->value();
  emitter << YAML::Key << "render_25d" << YAML::Value << ui_.render_25d->isChecked();
  emitter << YAML::Key << "source_type" << YAML::Value
          << ui_.source_combo->currentIndex();
  emitter << YAML::Key << "topic" << YAML::Value
          << ui_.topic->text().toStdString();
  emitter << YAML::Key << "file_path" << YAML::Value
          << ui_.filepath->text().toStdString();
  SaveQosConfig(emitter, qos_);
}

}  // namespace mapviz_plugins
