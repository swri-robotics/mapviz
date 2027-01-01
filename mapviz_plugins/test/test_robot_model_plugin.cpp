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
#include <QByteArray>
#include <QChar>
#include <QColor>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QImage>
#include <QLabel>
#include <QString>
#include <QTemporaryDir>
#include <Qt>
#include <QtGlobal>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include <mapviz/texture.hpp>
#include <mapviz_plugins/ply_header.hpp>
#include <mapviz_plugins/robot_model_plugin.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include "ui_robot_model_config.h"  // NOLINT(build/include_subdir)

namespace mapviz_plugins
{
class RobotModelPluginTest : public ::testing::Test
{
protected:
  using LinkGeometry = RobotModelPlugin::LinkGeometry;
  using Model25d = RobotModelPlugin::Model25d;

  static void ParseUrdf(RobotModelPlugin & plugin, const std::string & xml)
  {
    plugin.parseUrdf(xml);
  }

  static std::pair<int, int> BakeTextureSize(
    double width, double height, double scale, int max_size)
  {
    return RobotModelPlugin::BakeTextureSize(width, height, scale, max_size);
  }

  static std::vector<LinkGeometry> Geometries(const RobotModelPlugin & plugin)
  {
    return plugin.geometries_;
  }

  static void SelectSource(RobotModelPlugin & plugin, const QString & source)
  {
    plugin.ui_.source_combo->setCurrentText(source);
  }

  static std::string Status(const RobotModelPlugin & plugin)
  {
    return plugin.ui_.status->text().toStdString();
  }

  /// Chooses a file the way typing its name and pressing Enter does.
  static void EnterFile(RobotModelPlugin & plugin, const std::string & path)
  {
    plugin.ui_.filepath->setText(QString::fromStdString(path));
    plugin.FileEdited();
  }

  /// Does what the canvas does for every frame.  Without a model, that doesn't
  /// need OpenGL.
  static void DrawFrame(RobotModelPlugin & plugin)
  {
    ASSERT_TRUE(Geometries(plugin).empty());
    ASSERT_FALSE(plugin.has_description_);
    plugin.Transform();
    plugin.Draw(0.0, 0.0, 1.0);
  }

  /// The topic the plugin is subscribed to, or an empty string for none.
  static std::string SubscribedTopic(const RobotModelPlugin & plugin)
  {
    return plugin.description_sub_ ? plugin.description_sub_->get_topic_name() : "";
  }

  static size_t SubscribedDepth(const RobotModelPlugin & plugin)
  {
    return plugin.description_sub_->get_actual_qos().depth();
  }

  static LinkGeometry::MeshFace Face(
    const tf2::Vector3 & a, const tf2::Vector3 & b, const tf2::Vector3 & c,
    float brightness = 1.0f)
  {
    LinkGeometry::MeshFace face;
    face.verts = {a, b, c};
    face.brightness = {brightness, brightness, brightness};
    face.uvs = {{{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}}};
    return face;
  }

  using TexturePtr = std::shared_ptr<RobotModelPlugin::TextureData>;

  static std::vector<TexturePtr> RetiredTextures(const RobotModelPlugin & plugin)
  {
    return plugin.retired_textures_;
  }

  static void SetBaking(RobotModelPlugin & plugin, bool baking)
  {
    plugin.bake_in_progress_ = baking;
  }

  static bool NeedsBake(const RobotModelPlugin & plugin) {return plugin.urdf_dirty_;}

  static void ClearNeedsBake(RobotModelPlugin & plugin) {plugin.urdf_dirty_ = false;}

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

namespace
{
const char kBoxUrdf[] =
  "<robot name='box'>"
  "  <link name='base_link'>"
  "    <visual>"
  "      <origin xyz='0 0 0.5'/>"
  "      <geometry><box size='2 1 1'/></geometry>"
  "      <material name='red'><color rgba='1 0 0 1'/></material>"
  "    </visual>"
  "  </link>"
  "</robot>";

size_t CountFacesUp(const std::vector<mapviz_plugins::RobotModelPlugin::LinkGeometry> & geoms)
{
  size_t count = 0;
  for (const auto & geom : geoms) {
    for (const auto & face : geom.mesh_faces) {
      count += face.faces_up ? 1 : 0;
    }
  }
  return count;
}
}  // namespace

TEST_F(RobotModelPluginTest, KeepsEveryFaceAndMarksTheOnesFacingUp)
{
  // 2.5D shows the sides of a model, so the loader keeps them; the top-down
  // view still draws only the faces seen from straight above.
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, kBoxUrdf);
  const auto geoms = Geometries(plugin);
  ASSERT_EQ(1u, geoms.size());
  EXPECT_EQ(12u, geoms[0].mesh_faces.size());
  EXPECT_EQ(2u, CountFacesUp(geoms));
}

TEST_F(RobotModelPluginTest, Model25dKeepsHeightsAndShading)
{
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, kBoxUrdf);
  const Model25d model = mapviz_plugins::RobotModelPlugin::BuildModel25d(Geometries(plugin));

  ASSERT_EQ(36u, model.vertices.size());
  ASSERT_EQ(1u, model.batches.size());
  EXPECT_EQ(nullptr, model.batches[0].texture);
  EXPECT_EQ(0u, model.batches[0].first);
  EXPECT_EQ(36u, model.batches[0].count);
  // The box sits on the root link's origin, 1 m tall; its top corners are
  // the farthest from the root link, which allows for the robot tipping.
  EXPECT_DOUBLE_EQ(0.0, model.min_z);
  EXPECT_DOUBLE_EQ(1.0, model.max_z);
  EXPECT_NEAR(std::sqrt(1.0 * 1.0 + 0.5 * 0.5 + 1.0 * 1.0), model.radius, 1e-9);

  // Red, lit fully on top and dimmer on the sides.
  int top = 0;
  int side = 0;
  for (const auto & vertex : model.vertices) {
    EXPECT_EQ(0, vertex.rgba[1]);
    EXPECT_EQ(0, vertex.rgba[2]);
    EXPECT_EQ(255, vertex.rgba[3]);
    top += vertex.rgba[0] == 255 ? 1 : 0;
    side += vertex.rgba[0] < 255 ? 1 : 0;
  }
  EXPECT_EQ(6, top);
  EXPECT_EQ(30, side);
}

TEST_F(RobotModelPluginTest, Model25dBatchesByTexture)
{
  auto texture = std::make_shared<mapviz_plugins::RobotModelPlugin::TextureData>();
  texture->width = 1;
  texture->height = 1;
  texture->rgb_data = {255, 255, 255};

  LinkGeometry plain;
  plain.color = QColor(0, 0, 255);
  plain.mesh_faces.push_back(
    Face({0, 0, -2}, {1, 0, -2}, {0, 1, -2}, 0.5f));

  LinkGeometry textured;
  textured.textures = {texture};
  auto face = Face({0, 0, 3}, {1, 0, 3}, {0, 1, 3});
  face.texture = 0;
  textured.mesh_faces.push_back(face);
  textured.mesh_faces.push_back(Face({0, 0, 1}, {1, 0, 1}, {0, 1, 1}));

  const Model25d model =
    mapviz_plugins::RobotModelPlugin::BuildModel25d({textured, plain});

  // Plain colors first, then one run per texture.
  ASSERT_EQ(2u, model.batches.size());
  EXPECT_EQ(nullptr, model.batches[0].texture);
  EXPECT_EQ(6u, model.batches[0].count);
  EXPECT_EQ(texture, model.batches[1].texture);
  EXPECT_EQ(6u, model.batches[1].first);
  EXPECT_EQ(3u, model.batches[1].count);
  EXPECT_FLOAT_EQ(1.0f, model.vertices[7].u);
  EXPECT_DOUBLE_EQ(-2.0, model.min_z);
  EXPECT_DOUBLE_EQ(3.0, model.max_z);
  // The plain face's blue is shaded by its brightness.
  EXPECT_EQ(128, model.vertices[3].rgba[2]);
}

/// A fixed URDF joint named @p name from link @p parent to link @p child.
std::string FixedJoint(
  const std::string & name, const std::string & parent, const std::string & child)
{
  std::string xml = "<joint name='" + name + "' type='fixed'>";
  xml += "<parent link='" + parent + "'/><child link='" + child + "'/></joint>";
  return xml;
}

/// A URDF of links named @p names, each with a small box, joined by fixed
/// joints given as (parent, child) pairs.
std::string ChainUrdf(
  const std::vector<std::string> & names,
  const std::vector<std::pair<std::string, std::string>> & joints)
{
  std::string xml = "<robot name='chain'>";
  for (const auto & name : names) {
    xml += "<link name='" + name +
      "'><visual><geometry><box size='0.1 0.1 0.1'/></geometry></visual></link>";
  }
  for (const auto & [parent, child] : joints) {
    xml += "<joint name='" + child + "_joint' type='fixed'><parent link='" + parent +
      "'/><child link='" + child + "'/><origin xyz='0.01 0 0'/></joint>";
  }
  return xml + "</robot>";
}

TEST_F(RobotModelPluginTest, HandlesALongChainOfLinks)
{
  // Walking the links recursed once per link, and a chain of a few thousand
  // overflowed the stack.
  constexpr size_t kLinks = 30000;
  std::vector<std::string> names;
  std::vector<std::pair<std::string, std::string>> joints;
  for (size_t i = 0; i < kLinks; ++i) {
    names.push_back("link_" + std::to_string(i));
    if (i > 0) {
      joints.emplace_back(names[i - 1], names[i]);
    }
  }
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, ChainUrdf(names, joints));

  const auto geometries = Geometries(plugin);
  ASSERT_EQ(kLinks, geometries.size());
  EXPECT_EQ("link_0", geometries.front().name);
  EXPECT_EQ("link_29999", geometries.back().name);
}

TEST_F(RobotModelPluginTest, KeepsParentsBeforeChildrenInJointOrder)
{
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(
    plugin, ChainUrdf(
      {"root", "a", "a1", "b", "b1"},
      {{"root", "a"}, {"a", "a1"}, {"root", "b"}, {"b", "b1"}}));

  std::vector<std::string> order;
  for (const auto & geometry : Geometries(plugin)) {
    order.push_back(geometry.name);
  }
  EXPECT_EQ((std::vector<std::string>{"root", "a", "a1", "b", "b1"}), order);
}

TEST_F(RobotModelPluginTest, RejectsJointsThatDoNotFormATree)
{
  // urdf accepts these.  Walking the links went around a cycle forever,
  // adding its boxes until memory ran out, and urdf never frees the cycle.
  const std::string box =
    "<visual><geometry><box size='0.1 0.1 0.1'/></geometry></visual>";
  const std::string links =
    "<link name='root'>" + box + "</link><link name='a'>" + box + "</link>"
    "<link name='b'>" + box + "</link>";
  const std::string root_to_a = FixedJoint("root_a", "root", "a");
  const std::vector<std::string> not_trees = {
    root_to_a + FixedJoint("self", "a", "a"),
    FixedJoint("a_b", "a", "b") + FixedJoint("b_a", "b", "a"),
    root_to_a + FixedJoint("root_b", "root", "b") + FixedJoint("b_a", "b", "a"),
  };
  for (const auto & joints : not_trees) {
    SCOPED_TRACE(joints);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, "<robot name='r'>" + links + joints + "</robot>");
    EXPECT_TRUE(Geometries(plugin).empty());
  }

  // A tree of the same links loads.
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(
    plugin, "<robot name='r'>" + links + root_to_a + FixedJoint("a_b", "a", "b") + "</robot>");
  std::vector<std::string> names;
  for (const auto & geometry : Geometries(plugin)) {
    names.push_back(geometry.name);
  }
  EXPECT_EQ((std::vector<std::string>{"root", "a", "b"}), names);
}

TEST_F(RobotModelPluginTest, IgnoresXmlWithNoElement)
{
  // urdf::Model::initString() dereferenced a null root element for these.
  for (const char * xml : {
    "<!-- only a comment -->", "<?xml version=\"1.0\"?>",
    "<?xml version=\"1.0\"?><!-- <robot name='r'/> -->"})
  {
    SCOPED_TRACE(xml);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, xml);
    EXPECT_TRUE(Geometries(plugin).empty());
  }

  // Afterwards a real URDF still loads.
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, "<!-- only a comment -->");
  ParseUrdf(plugin, kBoxUrdf);
  EXPECT_EQ(1u, Geometries(plugin).size());
}

TEST_F(RobotModelPluginTest, BakesAt1Point5PixelsPerScreenPixel)
{
  // 2 by 1 meters at 0.01 meters per pixel: 300 by 150, under the cap.
  EXPECT_EQ(std::make_pair(300, 150), BakeTextureSize(2.0, 1.0, 0.01, 1000));
  EXPECT_EQ(std::make_pair(150, 300), BakeTextureSize(1.0, 2.0, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1000, 500), BakeTextureSize(2.0, 1.0, 0.001, 1000));
}

TEST_F(RobotModelPluginTest, BakeSizeOfAHugeModelStaysInRange)
{
  // A URDF can make a model of any size.  Converting sizes like these to int
  // overflowed, which is undefined.
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(std::make_pair(1000, 1), BakeTextureSize(1e30, 1.0, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1000, 1000), BakeTextureSize(1e30, 1e30, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1000, 1000), BakeTextureSize(inf, inf, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1000, 1), BakeTextureSize(inf, 1.0, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1, 1), BakeTextureSize(nan, nan, 0.01, 1000));
  EXPECT_EQ(std::make_pair(1, 1), BakeTextureSize(1e-30, 1e-30, 0.01, 1000));
}

TEST_F(RobotModelPluginTest, Model25dOfNothingIsEmpty)
{
  const Model25d model = mapviz_plugins::RobotModelPlugin::BuildModel25d({});
  EXPECT_TRUE(model.vertices.empty());
  EXPECT_TRUE(model.batches.empty());
}

TEST_F(RobotModelPluginTest, Render25dIsOffByDefault)
{
  mapviz_plugins::RobotModelPlugin plugin;
  plugin.LoadConfigPlugin(YAML::Load("source_type: 1\nalpha: 1.0\n"), "");
  YAML::Emitter emitter;
  emitter << YAML::BeginMap;
  plugin.SaveConfigPlugin(emitter, "");
  emitter << YAML::EndMap;
  const YAML::Node saved = YAML::Load(emitter.c_str());
  ASSERT_TRUE(saved["render_25d"]);
  EXPECT_FALSE(saved["render_25d"].as<bool>());
}

namespace
{
const char kHugeVertexCountPly[] =
  "ply\nformat ascii 1.0\nelement vertex 4294967295\n"
  "property float x\nproperty float y\nproperty float z\nend_header\n0 0 0\n";

const char kTrianglePly[] =
  "ply\nformat ascii 1.0\nelement vertex 3\n"
  "property float x\nproperty float y\nproperty float z\n"
  "element face 1\nproperty list uchar int vertex_indices\nend_header\n"
  "0 0 0\n1 0 0\n0 1 0\n3 0 1 2\n";

bool PlyFits(const std::string & data)
{
  std::istringstream in(data);
  return mapviz_plugins::PlyCountsFitFile(in, data.size());
}

std::string WriteMesh(const std::string & name, const std::string & data)
{
  const std::string path = testing::TempDir() + name;
  std::ofstream(path, std::ios::binary) << data;
  return path;
}

std::string MeshUrdf(const std::string & path, const std::string & scale = "1 1 1")
{
  return
    "<robot name='mesh'><link name='base_link'><visual><geometry>"
    "<mesh filename='file://" + path + "' scale='" + scale + "'/>"
    "</geometry></visual></link></robot>";
}

/// A folder of mesh and texture files, removed with it.
class MeshFolder
{
public:
  /// The full path of @p name, whose folder is created.
  std::string Path(const std::string & name) const
  {
    const std::filesystem::path path = std::filesystem::path(dir_.path().toStdString()) / name;
    std::filesystem::create_directories(path.parent_path());
    return path.string();
  }

  std::string Write(const std::string & name, const std::string & data) const
  {
    const std::string path = Path(name);
    std::ofstream(path, std::ios::binary) << data;
    return path;
  }

  std::string WriteImage(const std::string & name, const QColor & color) const
  {
    const std::string path = Path(name);
    QImage image(2, 2, QImage::Format_RGB32);
    image.fill(color);
    EXPECT_TRUE(image.save(QString::fromStdString(path)));
    return path;
  }

  /// Writes an OBJ mesh with a part for each of @p materials, which are the
  /// properties of an MTL material.  Part i is a triangle facing up whose
  /// corners are at (10 * i, 0), (10 * i + 1, 0) and (10 * i, 1).
  std::string WriteParts(const std::vector<std::string> & materials) const
  {
    std::string mtl;
    std::string obj = "mtllib parts.mtl\nvt 0 0\nvt 1 0\nvt 0 1\n";
    for (size_t i = 0; i < materials.size(); ++i) {
      const std::string name = "part_" + std::to_string(i);
      mtl += "newmtl " + name + "\n" + materials[i] + "\n";
      obj += "v " + std::to_string(10 * i) + " 0 0\n";
      obj += "v " + std::to_string(10 * i + 1) + " 0 0\n";
      obj += "v " + std::to_string(10 * i) + " 1 0\n";
      obj += "usemtl " + name + "\nf -3/1 -2/2 -1/3\n";
    }
    Write("meshes/parts.mtl", mtl);
    return Write("meshes/parts.obj", obj);
  }

private:
  QTemporaryDir dir_;
};
}  // namespace

TEST(PlyCountsFitFile, RejectsMoreElementsThanTheFileHolds)
{
  // Assimp allocated 4294967295 vertices for this 115 byte file and filled
  // 48 GB of memory.
  EXPECT_FALSE(PlyFits(kHugeVertexCountPly));
  // Each count fits in the six bytes of data, but together they do not.
  EXPECT_FALSE(
    PlyFits(
      "ply\nformat ascii 1.0\nelement vertex 6\nproperty float x\n"
      "element face 6\nproperty list uchar int vertex_indices\nend_header\n0\n0\n0\n"));
  // A count too long for any integer type.
  EXPECT_FALSE(
    PlyFits(
      "ply\nformat binary_little_endian 1.0\n"
      "element vertex 99999999999999999999999999\nproperty float x\nend_header\n"));
  // Assimp also reads an upper case magic number.
  EXPECT_FALSE(PlyFits("PLY\nformat ascii 1.0\nelement edge 1000\nproperty float x\nend_header\n"));
}

TEST(PlyCountsFitFile, AcceptsCountsTheFileCanHold)
{
  EXPECT_TRUE(PlyFits(kTrianglePly));
  std::string crlf = kTrianglePly;
  for (size_t i = crlf.find('\n'); i != std::string::npos; i = crlf.find('\n', i + 2)) {
    crlf.insert(i, "\r");
  }
  EXPECT_TRUE(PlyFits(crlf));
  // One binary vertex of three floats.
  std::string binary =
    "ply\nformat binary_little_endian 1.0\nelement vertex 1\n"
    "property float x\nproperty float y\nproperty float z\nend_header\n";
  binary.append(12, '\0');
  EXPECT_TRUE(PlyFits(binary));
  // No elements, and no newline after the header.
  EXPECT_TRUE(PlyFits("ply\nformat ascii 1.0\nend_header"));
}

TEST(PlyCountsFitFile, LeavesOtherFilesToAssimp)
{
  EXPECT_TRUE(PlyFits(""));
  EXPECT_TRUE(PlyFits("solid stl\nendsolid stl\n"));
  // A header that never ends.
  EXPECT_TRUE(PlyFits("ply\nformat ascii 1.0\nelement vertex 4294967295\n"));
}

TEST_F(RobotModelPluginTest, SkipsAPlyMeshThatDeclaresTooManyVertices)
{
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, MeshUrdf(WriteMesh("robot_model_huge.ply", kHugeVertexCountPly)));
  EXPECT_TRUE(Geometries(plugin).empty());

  // A PLY mesh whose counts fit still loads.
  ParseUrdf(plugin, MeshUrdf(WriteMesh("robot_model_triangle.ply", kTrianglePly)));
  const auto geometries = Geometries(plugin);
  ASSERT_EQ(1u, geometries.size());
  EXPECT_EQ(1u, geometries[0].mesh_faces.size());
}

TEST_F(RobotModelPluginTest, MirroredMeshesFaceTheRightWay)
{
  // A negative scale reversed the direction each triangle faces, and the
  // top-down view then drew the bottom of the mesh (#1239).
  const MeshFolder folder;
  folder.WriteImage("meshes/skin.png", Qt::red);
  const std::string mesh = folder.WriteParts({"Kd 1 1 1\nmap_Kd skin.png"});
  const std::vector<std::pair<std::string, bool>> scales = {
    {"1 1 1", true}, {"-1 1 1", true}, {"1 -1 1", true}, {"-1 -1 1", true},
    {"1 1 -1", false}, {"-1 1 -1", false}, {"-1 -1 -1", false}};
  for (const auto & [scale, faces_up] : scales) {
    SCOPED_TRACE(scale);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, MeshUrdf(mesh, scale));
    const auto geometries = Geometries(plugin);
    ASSERT_EQ(1u, geometries.size());
    ASSERT_EQ(1u, geometries[0].mesh_faces.size());
    const auto & face = geometries[0].mesh_faces[0];
    EXPECT_EQ(faces_up, face.faces_up);
    for (size_t i = 0; i < face.verts.size(); ++i) {
      EXPECT_FLOAT_EQ(faces_up ? 1.0f : 0.35f, face.brightness[i]);
      // Each corner keeps its own place in the texture, whose top is v = 0.
      EXPECT_FLOAT_EQ(std::abs(face.verts[i].x()), face.uvs[i][0]);
      EXPECT_FLOAT_EQ(1.0 - std::abs(face.verts[i].y()), face.uvs[i][1]);
    }
  }
}

namespace
{
/// A Collada file with the triangle (0, 0, 0), (1, 0, 0), (0, 1, 0), which faces
/// up, and @p nodes, which can use it as "#t".
std::string TriangleDae(
  const std::string & nodes, const std::string & unit = "1", const std::string & up = "Z_UP")
{
  return
    "<?xml version='1.0' encoding='utf-8'?>"
    "<COLLADA xmlns='http://www.collada.org/2005/11/COLLADASchema' version='1.4.1'>"
    "<asset><unit name='unit' meter='" + unit + "'/><up_axis>" + up + "</up_axis></asset>"
    "<library_geometries><geometry id='t' name='t'><mesh>"
    "<source id='p'><float_array id='pa' count='9'>0 0 0 1 0 0 0 1 0</float_array>"
    "<technique_common><accessor source='#pa' count='3' stride='3'>"
    "<param name='X' type='float'/><param name='Y' type='float'/><param name='Z' type='float'/>"
    "</accessor></technique_common></source>"
    "<vertices id='v'><input semantic='POSITION' source='#p'/></vertices>"
    "<triangles count='1'><input semantic='VERTEX' source='#v' offset='0'/><p>0 1 2</p>"
    "</triangles></mesh></geometry></library_geometries>"
    "<library_visual_scenes><visual_scene id='s'>" + nodes + "</visual_scene>"
    "</library_visual_scenes><scene><instance_visual_scene url='#s'/></scene></COLLADA>";
}

const char kUseTriangle[] = "<instance_geometry url='#t'/>";

using Triangle = std::vector<tf2::Vector3>;

/// Checks the corners of a face, starting from any of them.
void ExpectCorners(
  const Triangle & expected, const mapviz_plugins::RobotModelPlugin::LinkGeometry::MeshFace & face)
{
  size_t first = 0;
  while (first < 2 && expected[0].distance(face.verts[first]) > 1e-4) {
    ++first;
  }
  for (size_t i = 0; i < 3; ++i) {
    const tf2::Vector3 & corner = face.verts[(first + i) % 3];
    EXPECT_NEAR(0.0, expected[i].distance(corner), 1e-4)
      << "corner " << i << ": " << corner.x() << ", " << corner.y() << ", " << corner.z();
  }
}
}  // namespace

TEST_F(RobotModelPluginTest, AppliesTheTransformsInsideAMeshFile)
{
  // Mesh files can place, turn and scale their parts and give a unit.  All of
  // that was ignored (#1295).
  struct Case
  {
    std::string name;
    std::string dae;
    std::vector<Triangle> expected;
  };
  const std::string use = kUseTriangle;
  const std::vector<Case> cases = {
    {"plain", TriangleDae("<node>" + use + "</node>"), {{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}}},
    {"moved", TriangleDae("<node><translate>10 0 2</translate>" + use + "</node>"),
      {{{10, 0, 2}, {11, 0, 2}, {10, 1, 2}}}},
    {"scaled", TriangleDae("<node><scale>0.1 0.2 1</scale>" + use + "</node>"),
      {{{0, 0, 0}, {0.1, 0, 0}, {0, 0.2, 0}}}},
    {"turned", TriangleDae("<node><rotate>0 0 1 90</rotate>" + use + "</node>"),
      {{{0, 0, 0}, {0, 1, 0}, {-1, 0, 0}}}},
    {"in centimeters",
      TriangleDae("<node><translate>300 0 0</translate>" + use + "</node>", "0.01"),
      {{{3, 0, 0}, {3.01, 0, 0}, {3, 0.01, 0}}}},
    // The outer node applies last.
    {"nested", TriangleDae(
        "<node><translate>1 0 0</translate><node><rotate>0 0 1 90</rotate>"
        "<translate>5 0 0</translate>" + use + "</node></node>"),
      {{{1, 5, 0}, {1, 6, 0}, {0, 5, 0}}}},
    {"used twice", TriangleDae(
        "<node><translate>10 0 0</translate>" + use + "</node>"
        "<node><translate>20 0 0</translate>" + use + "</node>"),
      {{{10, 0, 0}, {11, 0, 0}, {10, 1, 0}}, {{20, 0, 0}, {21, 0, 0}, {20, 1, 0}}}},
    // RViz doesn't turn these upright either.
    {"y up", TriangleDae("<node>" + use + "</node>", "1", "Y_UP"),
      {{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}}}},
  };
  const MeshFolder folder;
  for (const Case & c : cases) {
    SCOPED_TRACE(c.name);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, MeshUrdf(folder.Write("mesh.dae", c.dae)));
    const auto geometries = Geometries(plugin);
    ASSERT_EQ(1u, geometries.size());
    ASSERT_EQ(c.expected.size(), geometries[0].mesh_faces.size());
    for (size_t i = 0; i < c.expected.size(); ++i) {
      const auto & face = geometries[0].mesh_faces[i];
      ExpectCorners(c.expected[i], face);
      EXPECT_TRUE(face.faces_up);
      EXPECT_FLOAT_EQ(1.0f, face.brightness[0]);
    }
  }
}

TEST_F(RobotModelPluginTest, ScalesAndPlacesAMeshAfterItsOwnTransforms)
{
  const MeshFolder folder;
  const std::string mesh = folder.Write(
    "mesh.dae", TriangleDae(
      "<node><translate>10 0 0</translate><rotate>0 0 1 90</rotate>" +
      std::string(kUseTriangle) + "</node>"));
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(
    plugin,
    "<robot name='mesh'><link name='base_link'><visual><origin xyz='0 0 5'/><geometry>"
    "<mesh filename='file://" + mesh + "' scale='2 3 1'/></geometry></visual></link></robot>");
  const auto geometries = Geometries(plugin);
  ASSERT_EQ(1u, geometries.size());
  ASSERT_EQ(1u, geometries[0].mesh_faces.size());
  ExpectCorners({{20, 0, 5}, {20, 3, 5}, {18, 0, 5}}, geometries[0].mesh_faces[0]);
}

TEST_F(RobotModelPluginTest, PartsMirroredInsideAMeshFileFaceTheRightWay)
{
  // A part can be mirrored by its file, the URDF, or both, which cancels out.
  const MeshFolder folder;
  const std::vector<std::tuple<std::string, std::string, bool>> scales = {
    {"-1 1 1", "1 1 1", true}, {"-1 1 1", "-1 1 1", true}, {"-1 1 1", "1 -1 1", true},
    {"1 1 1", "-1 1 1", true}, {"1 1 -1", "1 1 1", false}, {"1 1 -1", "-1 1 1", false},
    {"1 1 -1", "1 1 -1", true}, {"0.001 0.001 -0.001", "1 1 1", false}};
  for (const auto & [in_file, in_urdf, faces_up] : scales) {
    SCOPED_TRACE(in_file + " in the file, " + in_urdf + " in the URDF");
    const std::string mesh = folder.Write(
      "mesh.dae", TriangleDae("<node><scale>" + in_file + "</scale>" + kUseTriangle + "</node>"));
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, MeshUrdf(mesh, in_urdf));
    const auto geometries = Geometries(plugin);
    ASSERT_EQ(1u, geometries.size());
    ASSERT_EQ(1u, geometries[0].mesh_faces.size());
    EXPECT_EQ(faces_up, geometries[0].mesh_faces[0].faces_up);
    EXPECT_FLOAT_EQ(faces_up ? 1.0f : 0.35f, geometries[0].mesh_faces[0].brightness[0]);
  }
}

TEST_F(RobotModelPluginTest, ShadesPartsByTheirSlopeAfterTheTransforms)
{
  // Turned by 60 degrees, and squashed to a tenth of its height by the URDF, the
  // triangle is almost level.
  const MeshFolder folder;
  const std::string mesh = folder.Write(
    "mesh.dae", TriangleDae(
      "<node><rotate>1 0 0 60</rotate>" + std::string(kUseTriangle) + "</node>"));
  const std::vector<std::pair<std::string, double>> scales = {
    {"1 1 1", 0.5}, {"1 1 0.1", std::cos(std::atan(0.1 * std::tan(M_PI / 3.0)))}};
  for (const auto & [scale, up] : scales) {
    SCOPED_TRACE(scale);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, MeshUrdf(mesh, scale));
    const auto geometries = Geometries(plugin);
    ASSERT_EQ(1u, geometries.size());
    ASSERT_EQ(1u, geometries[0].mesh_faces.size());
    EXPECT_NEAR(0.35 + 0.65 * up, geometries[0].mesh_faces[0].brightness[0], 1e-4);
  }
}

TEST_F(RobotModelPluginTest, KeepsATextureForEachPartOfAMesh)
{
  // Every textured part was drawn with the first part's texture (#1239), and
  // tinted with the color of the first part without one.
  const MeshFolder folder;
  folder.WriteImage("meshes/red.png", Qt::red);
  folder.WriteImage("meshes/green.png", Qt::green);
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(
    plugin, MeshUrdf(
      folder.WriteParts(
        {"Kd 1 1 1\nmap_Kd red.png", "Kd 1 1 1\nmap_Kd green.png", "Kd 0 0 1",
          "Kd 1 1 1\nmap_Kd red.png"})));

  const auto geometries = Geometries(plugin);
  ASSERT_EQ(1u, geometries.size());
  ASSERT_EQ(4u, geometries[0].mesh_faces.size());
  // An image that two parts use is loaded once.
  EXPECT_EQ(2u, geometries[0].textures.size());

  const std::vector<uint8_t> red = {255, 0, 0};
  const std::vector<uint8_t> green = {0, 255, 0};
  const std::vector<std::vector<uint8_t>> expected = {red, green, {}, red};
  for (const auto & face : geometries[0].mesh_faces) {
    const auto part = static_cast<size_t>(std::lround(face.verts[0].x())) / 10;
    SCOPED_TRACE(part);
    ASSERT_LT(part, expected.size());
    ASSERT_EQ(!expected[part].empty(), face.texture.has_value());
    if (face.texture) {
      ASSERT_LT(*face.texture, geometries[0].textures.size());
      const auto & pixels = geometries[0].textures[*face.texture]->rgb_data;
      ASSERT_EQ(12u, pixels.size());
      EXPECT_EQ(expected[part], std::vector<uint8_t>(pixels.begin(), pixels.begin() + 3));
    } else {
      EXPECT_EQ(QColor(Qt::blue).rgb(), face.color.rgb());
    }
  }

  // 2.5D draws the plain part, then each texture without a tint.
  const Model25d model = mapviz_plugins::RobotModelPlugin::BuildModel25d(geometries);
  ASSERT_EQ(3u, model.batches.size());
  using Rgba = std::array<uint8_t, 4>;
  for (const auto & batch : model.batches) {
    EXPECT_EQ(
      batch.texture ? (Rgba{255, 255, 255, 255}) : (Rgba{0, 0, 255, 255}),
      model.vertices[batch.first].rgba);
  }
}

TEST_F(RobotModelPluginTest, FindsTexturesByPathOrUri)
{
  // The mesh's folder was put in front of absolute paths and URIs too, so
  // those textures weren't found (#1239).
  const MeshFolder folder;
  folder.WriteImage("meshes/beside.png", Qt::red);
  const std::string image =
    folder.WriteImage("share/robot_model_test_pkg/textures/skin.png", Qt::red);
  folder.Write("share/ament_index/resource_index/packages/robot_model_test_pkg", "");
  const QByteArray prefixes = qgetenv("AMENT_PREFIX_PATH");
  const std::string prefix = std::filesystem::path(folder.Path("share")).parent_path().string();
  qputenv(
    "AMENT_PREFIX_PATH",
    QByteArray::fromStdString(prefix) + QDir::listSeparator().toLatin1() + prefixes);

  const std::vector<std::pair<std::string, bool>> textures = {
    {"beside.png", true},
    {"../share/robot_model_test_pkg/textures/skin.png", true},
    {image, true},
    {"file://" + image, true},
    {"package://robot_model_test_pkg/textures/skin.png", true},
    {"package://robot_model_no_such_pkg/textures/skin.png", false},
    {"missing.png", false}};
  for (const auto & [texture, found] : textures) {
    SCOPED_TRACE(texture);
    mapviz_plugins::RobotModelPlugin plugin;
    ParseUrdf(plugin, MeshUrdf(folder.WriteParts({"Kd 0 0 1\nmap_Kd " + texture})));
    const auto geometries = Geometries(plugin);
    ASSERT_EQ(1u, geometries.size());
    ASSERT_EQ(1u, geometries[0].mesh_faces.size());
    EXPECT_EQ(found, geometries[0].mesh_faces[0].texture.has_value());
    EXPECT_EQ(found ? 1u : 0u, geometries[0].textures.size());
    // Without its texture, the part has its plain color.
    EXPECT_EQ(QColor(Qt::blue).rgb(), geometries[0].mesh_faces[0].color.rgb());
  }
  qputenv("AMENT_PREFIX_PATH", prefixes);
}

TEST_F(RobotModelPluginTest, FreesTexturesThatABakeUploadsAfterTheyAreReplaced)
{
  // Only textures that had already been uploaded were kept to be freed, so
  // replacing the robot before a bake uploaded them leaked them (#1241).
  const MeshFolder folder;
  folder.WriteImage("meshes/skin.png", Qt::red);
  const std::string mesh = folder.WriteParts({"Kd 1 1 1\nmap_Kd skin.png"});
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, MeshUrdf(mesh));
  const TexturePtr texture = Geometries(plugin).at(0).textures.at(0);

  SetBaking(plugin, true);
  ParseUrdf(plugin, kBoxUrdf);
  EXPECT_EQ((std::vector<TexturePtr>{texture}), RetiredTextures(plugin));
}

namespace
{
/// A texture that has the latest image, without needing OpenGL to make one.
class UploadedTexture : public mapviz::Texture
{
public:
  UploadedTexture()
  : Texture(Scaling::Mipmapped)
  {
    id_ = 7;
    current_ = true;
  }
};
}  // namespace

TEST_F(RobotModelPluginTest, OnlyKeepsReplacedTexturesThatNeedFreeing)
{
  // Without a bake running, a texture that was never uploaded has nothing to
  // free.  A hidden display never uploads any, and never frees any either.
  const MeshFolder folder;
  folder.WriteImage("meshes/skin.png", Qt::red);
  const std::string mesh = folder.WriteParts({"Kd 1 1 1\nmap_Kd skin.png"});
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, MeshUrdf(mesh));
  ParseUrdf(plugin, MeshUrdf(mesh));
  EXPECT_TRUE(RetiredTextures(plugin).empty());

  const TexturePtr texture = Geometries(plugin).at(0).textures.at(0);
  texture->gl_texture = UploadedTexture();
  ParseUrdf(plugin, kBoxUrdf);
  EXPECT_EQ((std::vector<TexturePtr>{texture}), RetiredTextures(plugin));
}

TEST_F(RobotModelPluginTest, UploadsAndBakesAgainAfterReleasingItsTextures)
{
  // In a new OpenGL context, textured robots were white, and a bake still
  // running shared textures with the old one (#1336).
  const MeshFolder folder;
  folder.WriteImage("meshes/skin.png", Qt::red);
  const std::string mesh = folder.WriteParts({"Kd 1 1 1\nmap_Kd skin.png"});
  mapviz_plugins::RobotModelPlugin plugin;
  ParseUrdf(plugin, MeshUrdf(mesh));
  const TexturePtr texture = Geometries(plugin).at(0).textures.at(0);
  texture->gl_texture = UploadedTexture();
  std::atomic_bool finished{false};
  StartBake(plugin, finished);
  ClearNeedsBake(plugin);

  plugin.ReleaseGl();
  EXPECT_TRUE(finished);
  EXPECT_TRUE(NeedsBake(plugin));
  EXPECT_TRUE(texture->gl_texture.NeedsUpload());
  EXPECT_EQ(texture, Geometries(plugin).at(0).textures.at(0));
  EXPECT_TRUE(RetiredTextures(plugin).empty());
}

namespace
{
rclcpp::Node::SharedPtr g_node;
}  // namespace

TEST_F(RobotModelPluginTest, SwitchingTheSourceLoadsWhatItsFieldShows)
{
  // Switching to the other source and back left the display without a robot,
  // although the topic or file was still filled in (#1240).
  auto publisher = g_node->create_publisher<std_msgs::msg::String>(
    "robot_model_source_test", rclcpp::QoS(1).transient_local());
  std_msgs::msg::String description;
  description.data = kBoxUrdf;
  publisher->publish(description);
  const MeshFolder folder;
  const std::string file = folder.Write(
    "two_links.urdf", ChainUrdf({"base", "tip"}, {{"base", "tip"}}));

  mapviz_plugins::RobotModelPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(
    YAML::Load(
      "source_type: 0\ntopic: /robot_model_source_test\nqos_depth: 3\nfile_path: " + file),
    "");

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(g_node);
  for (int round = 0; round < 2; ++round) {
    SCOPED_TRACE(round);
    // The topic is subscribed to again, which delivers the latched message.
    ASSERT_EQ("/robot_model_source_test", SubscribedTopic(plugin));
    EXPECT_EQ(3u, SubscribedDepth(plugin));
    for (int i = 0; i < 1000 && Geometries(plugin).empty(); ++i) {
      executor.spin_some();
      QCoreApplication::processEvents();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_EQ(1u, Geometries(plugin).size());

    SelectSource(plugin, "File");
    EXPECT_EQ("", SubscribedTopic(plugin));
    EXPECT_EQ(2u, Geometries(plugin).size());

    SelectSource(plugin, "Topic");
    EXPECT_TRUE(Geometries(plugin).empty());
    EXPECT_EQ("Waiting for description on /robot_model_source_test", Status(plugin));
  }
}

TEST_F(RobotModelPluginTest, SwitchingToASourceWithNothingFilledInSaysSo)
{
  mapviz_plugins::RobotModelPlugin plugin;
  plugin.SetNode(*g_node);
  SelectSource(plugin, "File");
  EXPECT_EQ("No file selected", Status(plugin));
  SelectSource(plugin, "Topic");
  EXPECT_EQ("No topic", Status(plugin));
  EXPECT_EQ("", SubscribedTopic(plugin));
}

TEST_F(RobotModelPluginTest, DropsTheOldModelWhenANewFileDoesNotLoad)
{
  // The old robot stayed on the map, and drawing it replaced the error with
  // "OK" (#1366).
  const MeshFolder folder;
  const std::string good = folder.Write("good.urdf", kBoxUrdf);
  const std::string missing = folder.Path("missing.urdf");
  const std::vector<std::pair<std::string, std::string>> bad_files = {
    {missing, "Cannot open file: " + missing},
    {folder.Write("robot.xacro", kBoxUrdf), "Cannot load .xacro files directly"},
    {folder.Write("broken.urdf", "<robot name='r'><link"), "Failed to parse URDF"},
    {folder.Write("empty.urdf", "<!-- -->"), "Failed to parse URDF: it has no elements"},
    {"", "No file selected"},
  };
  mapviz_plugins::RobotModelPlugin plugin;
  plugin.SetNode(*g_node);
  SelectSource(plugin, "File");
  for (const auto & [path, error] : bad_files) {
    SCOPED_TRACE(error);
    EnterFile(plugin, good);
    ASSERT_EQ(1u, Geometries(plugin).size());

    EnterFile(plugin, path);
    DrawFrame(plugin);
    EXPECT_EQ(error, Status(plugin));
  }
}

TEST_F(RobotModelPluginTest, DropsTheOldModelWhenANewDescriptionDoesNotLoad)
{
  // As for a file, when one arrives on the topic (#1366).
  mapviz_plugins::RobotModelPlugin plugin;
  plugin.SetNode(*g_node);
  ParseUrdf(plugin, kBoxUrdf);
  ASSERT_EQ(1u, Geometries(plugin).size());

  ParseUrdf(plugin, "not a description");
  DrawFrame(plugin);
  EXPECT_EQ("Failed to parse URDF", Status(plugin));

  ParseUrdf(plugin, kBoxUrdf);
  EXPECT_EQ(1u, Geometries(plugin).size());
}

TEST_F(RobotModelPluginTest, LoadingAConfigDoesNotLoadTheOldFile)
{
  // Switching the source loads what its field shows, so a config has to fill
  // in the fields first.  Otherwise the old file's robot stays when the new
  // file can't be opened.
  const MeshFolder folder;
  const std::string old_file = folder.Write("old.urdf", kBoxUrdf);
  mapviz_plugins::RobotModelPlugin plugin;
  plugin.SetNode(*g_node);
  plugin.LoadConfigPlugin(YAML::Load("source_type: 0\nfile_path: " + old_file), "");
  EXPECT_TRUE(Geometries(plugin).empty());

  const std::string new_file = folder.Path("missing.urdf");
  plugin.LoadConfigPlugin(YAML::Load("source_type: 1\nfile_path: " + new_file), "");
  EXPECT_TRUE(Geometries(plugin).empty());
  EXPECT_EQ("Cannot open file: " + new_file, Status(plugin));

  plugin.LoadConfigPlugin(YAML::Load("source_type: 0\nfile_path: " + old_file), "");
  plugin.LoadConfigPlugin(YAML::Load("source_type: 1"), "");
  EXPECT_EQ(1u, Geometries(plugin).size());
}

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  g_node = std::make_shared<rclcpp::Node>("test_robot_model_plugin");

  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();

  g_node.reset();
  rclcpp::shutdown();
  return result;
}
