---
title: "Tile Map"
description: "Projects a geo-referenced multi-resolution tile map into the scene. Built-in sources include Carto, OpenStreetMap, Stamen (via Stadia Maps), USGS Satellite, and Bing Maps, and custom or local WMTS tile servers can also be configured. Downloaded tiles are cached on disk for offline use."
image: "satellite.png"
details: |
  See [Setting up the Tile Map](/mapviz/guides/tile_map_setup) for how to choose a source, add an API key, set your location, use another tile server, and troubleshoot a missing map.

  **2.5D rendering.** Checking *2.5D rendering* adds depth cues to the map while keeping an orthographic top-down projection, so all other displays remain aligned with it. Steep ground is shaded darker using elevation data from the [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/). Buildings and trees are extruded upward on screen in proportion to their height, by the shared **2.5D Lean** setting in the main panel (see [Usage](/mapviz/usage/)). Because shading is uniform rather than directional and nothing casts shadows, the map looks consistent at any rotation. Buildings and trees appear when zoomed in to 3 m/px and 1.5 m/px respectively. Building outlines and heights come from [OpenStreetMap](https://www.openstreetmap.org/) via the [Overpass API](https://wiki.openstreetmap.org/wiki/Overpass_API) or from Stadia Maps vector tiles; downloaded areas are cached on disk for 30 days. Trees are detected from aerial imagery or loaded from woods and individual trees mapped in OpenStreetMap. Roofs and treetops can be textured with the map imagery.

  ![Tile Map with 2.5D rendering, showing satellite imagery with extruded trees and buildings](/mapviz/assets/images/mapviz.png)

  The on-map elevation attribution is abbreviated. Full attribution wording for the underlying datasets is listed in the [Terrain Tiles attribution documentation](https://github.com/tilezen/joerd/blob/master/docs/attribution.md) (for example, in the United States: "3DEP (formerly NED) and global GMTED2010 and SRTM terrain data courtesy of the U.S. Geological Survey.").

  **Topographic map.** Checking *Topographic map* draws contour lines over the imagery from the same elevation data. Every fifth line is an index contour, drawn thicker and labeled with its elevation in meters; labels remain upright regardless of map rotation. Contours are traced from the visible elevation tiles and drawn as vector lines rather than raster tiles, so they stay crisp at any zoom. Topographic contours work independently or together with 2.5D rendering; when both are enabled, contours are drawn on the shaded terrain beneath buildings and trees.

  **Offline elevation datasets.** Terrain shading and contour lines can read elevation from local files instead of downloading tiles. An elevation set consists of a `.geo` metadata file and a directory of Terrarium-encoded PNG tiles matching the Multires Image layout (`layer0/tile00000x00000.png`, etc.). The `make_elevation_set` script builds a set either by downloading AWS Terrain Tiles for a bounding box or by converting a local DEM (GeoTIFF or any raster format supported by GDAL, converting elevations in feet to meters). It requires GDAL's Python bindings (`python3-gdal`):

  ```
  # Download Terrain Tiles for a bounding box (south west north east):
  ros2 run tile_map make_elevation_set terrarium --bounds 29.40 -98.70 29.50 -98.55 --output ~/.map_tiles --name swri_elevation

  # Convert a local DEM (for example, a USGS 3DEP 1 m GeoTIFF):
  ros2 run tile_map make_elevation_set dem USGS_1M_14_x53y326.tif --output ~/.map_tiles --name swri_1m --attribution "USGS 3DEP"
  ```

  Datasets use geographic (longitude/latitude) coordinates unless `--projection utm` is passed; `--resolution` sets the pixel size in meters, and `--bounds` crops an input DEM. If the west bound is greater than the east bound, as in `--bounds -17.1 179.8 -16.6 -179.8`, the area crosses 180 degrees longitude. AWS Terrain Tiles reach roughly 5 m/px (zoom 15), so a 1 m local DEM yields much finer contours. Set *Elevation* to *Files, else online* or *Files only* to use local sets. When multiple sets cover the center of the view, the highest-resolution set (smallest meters per pixel) is selected. The `mapviz_tile_loader` node ignores elevation sets, so they can share a directory with imagery tile sets. Running `make_elevation_set` again with the same `--name` replaces the set; it refuses to replace a folder or `.geo` file it didn't make.

  **Attribution.** The required credit line for the active imagery source (for example, "© OpenStreetMap contributors, © CARTO" for Carto, or the regional imagery providers next to the Bing logo for Bing Maps) is drawn in the bottom-right corner of the canvas. For elevation data, `tile_map` always credits Mapzen and the global Terrain Tiles sources, and from zoom level 7 inward adds regional dataset credits (United States, Canada, Mexico, Europe, Austria, Norway, United Kingdom, Australia, New Zealand, and the Arctic) when the view overlaps their approximate bounding boxes from the [Terrain Tiles data sources list](https://github.com/tilezen/joerd/blob/master/docs/data-sources.md). `make_elevation_set` records the matching regional attribution for `--bounds` (unless overridden with `--attribution`) and writes an `ATTRIBUTION.md` file in the output directory documenting the source credits and processing steps. Please follow each data source's attribution and redistribution terms.
parameters:
  - name: "Source"
    description: "The tile source to display."
  - name: "Base URL"
    description: "A template URL used to request map tiles, where `{level}` (or `{z}`), `{x}`, and `{y}` are replaced with tile coordinates (for example, `http://tile.stamen.com/terrain/{level}/{x}/{y}.png`)."
  - name: "API Key"
    description: "Shown instead of Base URL when `Carto`, `Bing Maps (terrain)`, or a `Stamen` source is selected. Enter the service's API key and click `Save` to load tiles (without a key, Carto returns an \"API KEY REQUIRED\" placeholder tile). Keys can be created at [carto.com/basemaps/apikey](https://carto.com/basemaps/apikey) and [Stadia Maps](https://client.stadiamaps.com/) (used by the Stamen sources). Bing Maps keys work only for enterprise accounts until June 30, 2028; see [Bing Maps and Azure Maps](/mapviz/guides/tile_map_setup/#bing-maps-and-azure-maps). Keys are stored in the config as `carto_api_key`, `bing_api_key`, and `stadia_api_key`."
  - name: "Max Zoom"
    description: "Maximum zoom level requested from the tile source."
  - name: "2.5D rendering"
    description: "Enables 2.5D terrain shading and feature extrusion (off by default). Reveals the 2.5D options below, stored under `render_25d` in the config."
  - name: "Terrain"
    description: "Shades slopes darker in proportion to steepness regardless of aspect, leaving flat ground unchanged (config key: `terrain_shading`)."
  - name: "Shading"
    description: "Maximum darkening on the steepest slopes, from 0 to 100% (config key: `shading_strength`, `0.0` to `1.0`)."
  - name: "Exaggeration"
    description: "Vertical multiplier applied to terrain heights before computing slope shading, making gentle relief visible (config key: `exaggeration`)."
  - name: "Buildings"
    description: "Extrudes buildings when zoomed to 3 m/px or closer. Uses the OSM `height` tag when present, falling back to `3.5 m * building:levels + 1 m`, or a default height for the building type (config key: `buildings`)."
  - name: "Building data"
    description: "*OpenStreetMap (Overpass)* requires no API key, though loading an uncached area can take up to a minute when public Overpass servers are busy (customizable via `overpass_url`). *Stadia vector tiles* uses the Stadia API key configured on a Stamen source (config key: `building_source`, `overpass` or `stadia`)."
  - name: "Trees"
    description: "Extrudes trees when zoomed to 1.5 m/px or closer (config key: `trees`)."
  - name: "Tree data"
    description: "*From the imagery* detects tree canopy in satellite or aerial imagery and populates it with circular crowns (not applicable to styled street maps). *OpenStreetMap* uses mapped woods, forests, and individual trees from the building data query (config key: `tree_source`, `imagery` or `osm`)."
  - name: "Textures"
    description: "Textures roofs and treetops with the underlying map imagery instead of solid colors, falling back to solid colors until imagery loads (config key: `imagery_textures`)."
  - name: "Lean"
    description: "Set by **2.5D Lean** in the main panel, which all 2.5D displays share. A `lean` key saved in this display's config by an older mapviz is read into that setting when the config is opened."
  - name: "Topographic map"
    description: "Draws elevation contour lines over the map (off by default). Reveals the contour options below, stored under `topographic` in the config."
  - name: "Interval"
    description: "Vertical spacing between contour lines in meters. *Auto* chooses a 1, 2, or 5 × 10ⁿ m interval based on the zoom level (config key: `contour_interval`, where `0` is Auto)."
  - name: "Labels"
    description: "Labels every fifth (index) contour line with its elevation in meters (config key: `contour_labels`)."
  - name: "Line color"
    description: "Contour line color; index labels use a darker shade of the same color (config key: `contour_color`, e.g. `#a0522d`)."
  - name: "Elevation"
    description: "Elevation data source, shown when terrain shading or contours are enabled: *Online* (AWS Terrain Tiles), *Files, else online* (local elevation set covering the center of the view, falling back to AWS Terrain Tiles elsewhere), or *Files only* (offline only) (config key: `elevation_source`: `online`, `local_then_online`, or `local`)."
  - name: "Elevation files"
    description: "Directory searched (including subdirectories) for `.geo` elevation sets. Press Enter to rescan after adding sets (config key: `elevation_directory`, default `~/.map_tiles`)."
---
