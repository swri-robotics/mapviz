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

#ifndef TILE_MAP__MAP_25D_HPP_
#define TILE_MAP__MAP_25D_HPP_

#include <QElapsedTimer>
#include <QImage>
#include <QString>

#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <mapviz/lean_25d.hpp>
#include <tile_map/building_layer.hpp>
#include <tile_map/elevation_set.hpp>
#include <tile_map/local_terrain_view.hpp>
#include <tile_map/scene_25d.hpp>
#include <tile_map/terrain.hpp>
#include <tile_map/tree_layer.hpp>
#include <tile_map/tile_map_view.hpp>
#include "swri_transform_util/transform.h"
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tile_map/image_cache.hpp>
#include <tile_map/tile_source.hpp>

namespace tile_map
{
class WmtsSource;

/// Where trees come from.
enum class TreeSource
{
  /// Canopy picked out of the imagery being drawn.
  Imagery,
  /// Woods, forests and single trees mapped in OpenStreetMap, from the same
  /// download as the buildings.
  Map,
};

/**
 * The layers tile_map draws over its imagery when "2.5D rendering" is on.
 *
 * Everything stays in mapviz's top-down view and is lit evenly from every
 * direction, with no light source and no shadows.  Depth comes from shading
 * steep ground and from buildings and trees whose tops lean up the screen in
 * proportion to their height, so the imagery and every other plugin stay
 * where they are on the map.
 *
 * Runs on the render thread: the setters only record what changed, and
 * anything that touches OpenGL waits for Draw().  The triangles are built on
 * a worker thread from copies of what is in view, and the last ones built
 * keep being drawn until the new ones are ready.
 */
class Map25d
{
public:
  explicit Map25d(rclcpp::Logger logger = rclcpp::get_logger("tile_map::Map25d"));
  /// Waits for a build in progress.
  ~Map25d();

  void SetLogger(rclcpp::Logger logger);

  /// Relief shading from elevation tiles.
  void SetTerrainEnabled(bool enabled) {terrain_enabled_ = enabled;}
  bool TerrainEnabled() const {return terrain_enabled_;}

  void SetShading(const ShadingParameters & shading);
  const ShadingParameters & Shading() const {return shading_;}

  /// Whether to shade from elevation sets on disk, and where they are.
  void SetElevationSource(
    ElevationSource source, const std::shared_ptr<const ElevationLibrary> & library);

  /// Buildings standing up out of the map.
  void SetBuildingsEnabled(bool enabled);
  bool BuildingsEnabled() const {return buildings_enabled_;}

  /// Trees standing up out of the map.
  void SetTreesEnabled(bool enabled) {trees_enabled_ = enabled;}
  bool TreesEnabled() const {return trees_enabled_;}
  void SetTreeSource(TreeSource source) {tree_source_ = source;}
  TreeSource GetTreeSource() const {return tree_source_;}

  /// The imagery tile_map is drawing, for finding trees in.
  void SetImagery(const std::shared_ptr<TileSource> & source, const ImageCachePtr & cache);

  /// The most trees drawn at once; beyond it, those farthest from the middle
  /// of the view are left out.
  static constexpr size_t MAX_CROWNS = 15000;
  /// While data is arriving, rebuilds of the buildings and trees start at most
  /// this often; turning the map or changing the lean never needs a rebuild.
  static constexpr double REBUILDS_PER_SECOND = 4.0;

  /// The imagery tiles tile_map has drawn this frame and their revision (see
  /// TileMapView::DrawnTiles()), for draping over roofs and treetops.
  void SetDrawnTiles(std::vector<ImageryTile> tiles, uint64_t revision);

  /// Whether roofs and treetops show the imagery that was under them, rather
  /// than plain colors.
  void SetImageryTextures(bool enabled) {imagery_textures_ = enabled;}
  bool ImageryTextures() const {return imagery_textures_;}

  /// How far the top of a building or tree moves up the screen per meter of
  /// height (0 draws them flat).
  /// The lean decides how far outside the view tall things can reach into it,
  /// so a new lean also makes a new cull area.
  void SetLean(double lean)
  {
    if (lean != lean_) {
      lean_ = lean;
      cull_.reset();
    }
  }
  double Lean() const {return lean_;}

  /// Where building data comes from, and what that needs.
  BuildingLayer & Buildings() {return *buildings_;}
  const BuildingLayer & Buildings() const {return *buildings_;}

  /// The transforms from WGS84 into the frame being drawn, for what
  /// DrawGround() and DrawRaised() draw.  They differ in a frame of longitudes
  /// and latitudes, where the ground can be drawn again on the other side of
  /// 180 degrees but the view's buildings and trees have to be together.
  void SetTransform(
    const swri_transform_util::Transform & ground, const swri_transform_util::Transform & raised);

  /// The area being drawn: its center, meters per pixel and size in pixels.
  void SetView(double latitude, double longitude, double scale, int32_t width, int32_t height);

  /// Draws the enabled layers.  Needs the canvas's GL context.
  void Draw()
  {
    DrawGround();
    DrawRaised();
  }

  /// Draws what lies flat on the ground (the terrain shading), so that other
  /// ground layers can go between it and DrawRaised().
  void DrawGround();

  /// True if the shading comes from an elevation set that crosses 180 degrees
  /// longitude, so that it can reach past the end of the map.
  bool GroundCrosses180() const
  {
    return terrain_enabled_ && local_terrain_.Set() && local_terrain_.Set()->Crosses180();
  }

  /// Draws what stands up out of the map: buildings and trees.
  void DrawRaised();

  /// Downloads and works out everything again, including what failed before.
  /// The view has to be set again.  Clear the imagery's cache first, since
  /// trees are looked for in it.  Needs the canvas's GL context.
  void ResetCache();

  /// Frees the textures, which are made again if this is drawn again.  Needs
  /// the canvas's GL context.
  void ReleaseTextures();

  /// Credit lines for the data the enabled layers draw.
  QString Attribution(const ViewBounds & view) const;

  /// Progress or a problem to show in the status line; empty when there is
  /// nothing to say.
  QString Status(bool & is_error) const;

  /// The cache that downloads elevation tiles, to connect to its errors.
  ImageCachePtr GetTerrainImageCache();

  /// Turns a downloaded Terrarium tile into its shading overlay.  Returns a
  /// null image if `url` isn't a Terrarium tile URL.
  static QImage ShadeTerrariumTile(
    const QImage & image, const QString & url, const ShadingParameters & shading);

private:
  std::shared_ptr<WmtsSource> terrain_source_;
  TileMapView terrain_view_;
  bool terrain_enabled_ = true;
  /// Shading from an elevation set on disk, used instead of terrain_view_
  /// when one covers the view (see SetElevationSource()).
  LocalTerrainView local_terrain_;
  ElevationSource elevation_source_ = ElevationSource::Online;
  std::shared_ptr<const ElevationLibrary> library_;
  /// Set when only local elevation is wanted and none covers the view.
  bool no_local_terrain_ = false;
  ShadingParameters shading_;
  /// Set when the shading changes; the textures are rebuilt in Draw(), where
  /// the GL context is current.
  bool refresh_textures_ = false;

  /// True when the building layer's data is needed: for buildings, or for
  /// the trees OpenStreetMap maps.
  bool MapDataNeeded() const;

  /// Moves the area kept by Cull() when the view nears its edge or zooms.
  void UpdateCullArea();

  /// Leaves out what is off screen and, beyond MAX_CROWNS, the trees
  /// farthest from the middle of the view.
  void Cull(
    std::vector<const ProjectedBuilding *> & buildings,
    std::vector<const ProjectedCrown *> & crowns);

  /// The area kept when culling: a circle in the frame being drawn, larger
  /// than the view so that small pans don't change what is drawn (which would
  /// rebuild it).  Moved when the view nears its edge or zooms.
  struct CullArea
  {
    tf2::Vector3 center;
    double radius;
    double view_radius;
    double scale;
  };
  std::optional<CullArea> cull_;
  uint64_t cull_generation_ = 0;
  /// The transform for buildings and trees.
  swri_transform_util::Transform transform_;

  /// The last view passed to SetView(), for layers that need it again.
  struct View
  {
    double latitude;
    double longitude;
    double scale;
    int32_t width;
    int32_t height;
  };
  std::optional<View> view_;

  std::unique_ptr<BuildingLayer> buildings_;
  bool buildings_enabled_ = true;
  TreeLayer trees_;
  bool trees_enabled_ = true;
  TreeSource tree_source_ = TreeSource::Imagery;
  double lean_ = mapviz::DEFAULT_LEAN;
  bool imagery_textures_ = true;
  std::vector<ImageryTile> drawn_tiles_;
  uint64_t drawn_tiles_revision_ = 0;
  /// Where the drawn tiles' images come from, for packing the atlas.
  ImageCachePtr imagery_cache_;
  /// The atlas last packed (null: none yet) and the drawn tiles' revision
  /// it was packed from.
  std::shared_ptr<const ImageryAtlas> atlas_;
  uint64_t atlas_revision_ = 0;
  /// What is in view, collected and culled again only when the data, the
  /// layers shown or the culled area change (`collected_revision_`).
  std::vector<const ProjectedBuilding *> collected_buildings_;
  std::vector<const ProjectedCrown *> collected_crowns_;
  uint64_t collected_revision_ = 0;

  /// What a build on the worker thread hands back.
  struct BuildResult
  {
    Mesh25d mesh;
    /// Set when the build packed a new atlas, for the next builds to reuse.
    std::shared_ptr<const ImageryAtlas> atlas;
    uint64_t atlas_revision = 0;
  };
  /// Starts building what is in view on the worker thread.
  void StartBuild(
    const std::vector<const ProjectedBuilding *> & buildings,
    const std::vector<const ProjectedCrown *> & crowns);
  /// The build in progress, if any (see StartBuild()).
  std::future<BuildResult> build_;
  /// The revision of the last build started, and when it started.
  std::optional<uint64_t> started_revision_;
  QElapsedTimer since_build_;
  Renderer25d renderer_;
};
}  // namespace tile_map

#endif  // TILE_MAP__MAP_25D_HPP_
