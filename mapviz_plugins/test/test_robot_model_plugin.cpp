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
#include <QDir>
#include <QImage>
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
#include <utility>
#include <vector>

#include <mapviz_plugins/ply_header.hpp>
#include <mapviz_plugins/robot_model_plugin.hpp>
#include <tf2/LinearMath/Vector3.hpp>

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

int main(int argc, char ** argv)
{
  // The plugins build QWidget based config panels in their constructors, so a
  // QApplication has to exist first.  The test runs headless; see the ENV set
  // on this target in CMakeLists.txt.
  QApplication app(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
