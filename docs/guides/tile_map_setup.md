---
title: Setting up the Tile Map
parent: Guides
nav_order: 1
has_children: false
---

# Setting up the Tile Map display
{: .no_toc }

The `tile_map` display draws street maps and satellite imagery under your data,
downloading them from a map server as you pan and zoom.

1. TOC
{:toc}

## Choose a display

Mapviz offers two imagery displays depending on where your maps come from and
whether you need offline access.

| You want | Use |
|:-|:-|
| A map or satellite imagery, with an internet connection | `tile_map` with a built-in source (this guide) |
| Tiles from another server, or your own | `tile_map` with a [custom source](#use-another-tile-server) |
| Your own GeoTIFF imagery, without a connection | `tile_map` with [local tiles]({{ site.baseurl }}/guides/local_tile_map_imagery), or [`multires_image`]({{ site.baseurl }}/guides/multires_image_setup) |
| Imagery that switches by itself as the vehicle moves between sites | [`multires_image`]({{ site.baseurl }}/guides/multires_image_setup) with `mapviz_tile_loader` |

## Quick start

These steps use OpenStreetMap, which doesn't need an API key.

1. Install Mapviz and the display:

   ```bash
   sudo apt install ros-$ROS_DISTRO-mapviz ros-$ROS_DISTRO-tile-map
   ```

2. Start Mapviz with the example launch file. It also publishes an origin, which
   Mapviz needs to place the map:

   ```bash
   ros2 launch mapviz mapviz.launch.py
   ```

3. Set **Fixed Frame** to `map`.
4. Click **Add** and choose `tile_map`.
5. Set the display's **Source** to `OpenStreetMap`.

The example's origin is at Southwest Research Institute in San Antonio, Texas,
so that's where the map appears.

![The tile_map display showing OpenStreetMap]({{ site.baseurl | append: '/assets/images/' }}tile-map-setup.jpg)

## Set the origin to your location

ROS positions are in meters from some origin, and map tiles are in latitude and
longitude. `initialize_origin.py`, from `swri_transform_util`, connects the two
by publishing the latitude and longitude of a local frame's origin on
`/local_xy_origin`. Without it, the display can't draw anything, and its status
says `No transform between ...`.

Run it with your own location in your launch file:

```python
launch_ros.actions.Node(
    package='swri_transform_util',
    executable='initialize_origin.py',
    name='initialize_origin',
    parameters=[{
        'local_xy_frame': 'map',
        'local_xy_origin': 'my_site',
        'local_xy_origins': """[
            {"name": "my_site",
             "latitude": 29.45196669,
             "longitude": -98.61370577,
             "altitude": 233.719,
             "heading": 0.0}
        ]""",
    }],
)
```

- `local_xy_frame` is the TF frame whose origin is at that location.
- `local_xy_origin` picks an entry of `local_xy_origins` by name. Set it to
  `auto` to use the first GPS fix instead.
- Mapviz's **Fixed Frame** must be `local_xy_frame`, or a frame that TF connects
  to it.

## Choose a source

The `tile_map` display includes several built-in street map and satellite
sources, with varying API key requirements and zoom limits.

| Source | Shows | API key | Zoom levels |
|:-|:-|:-|:-|
| `Carto` (default) | Street map | [Carto](https://carto.com/basemaps/apikey) | to 18 |
| `OpenStreetMap` | Street map | None | to 19 |
| `USGS Satellite` | Aerial imagery of the United States | None | to 16 |
| `Bing Maps (terrain)` | Satellite imagery | Bing Maps enterprise accounts only; see [below](#bing-maps-and-azure-maps) | depends on the area |
| `Stamen (terrain)`, `Stamen (toner)`, `Stamen (watercolor)` | Styled maps | [Stadia Maps](https://client.stadiamaps.com/) | to 19 |

Each zoom level doubles the detail of the one before. Level 16 is about 2.4 m
per pixel at the equator, and level 19 is about 0.3 m.

Each provider has its own terms, and several limit commercial or heavy use.
Check them before you rely on a source. Mapviz draws the credit line for these
sources in the bottom-right corner of the map. It doesn't draw one for a custom
source.

### Add an API key

Carto, Bing, and Stadia need a key. Without one, Carto's tiles just say
`API KEY REQUIRED`.

1. Create a key on the provider's site. The table above links to Carto and
   Stadia.
2. Choose the source. The **Base URL** field changes to **Carto API Key** (or
   **Bing API Key** or **Stadia API Key**).
3. Paste the key and click **Save**. One Stadia key covers all the Stamen
   sources.
4. Save the Mapviz config with **File > Save Config**, or the key is lost when
   you open another config.

You can also put the key in the config file yourself:

```yaml
displays:
  - type: mapviz_plugins/tile_map
    name: map
    config:
      source: Carto
      carto_api_key: "<your key>"
```

The other keys are `bing_api_key` and `stadia_api_key`.

> **Keep your keys private.** Keys are saved as plain text in the config file,
> so don't commit a config with a key to a public repository. The API key field
> also shows the key, so check screenshots before you share them. Mapviz replaces
> keys with `...` in its log and status messages, unless a custom source has the
> key in the address's path instead of after the `?`.

### Bing Maps and Azure Maps

Microsoft is replacing Bing Maps with Azure Maps. Bing Maps has already been
shut off for free (Basic) accounts. Enterprise accounts can use it until
June 30, 2028. See
[Microsoft's notice](https://learn.microsoft.com/en-us/bingmaps/getting-started/bing-maps-dev-center-help/getting-a-bing-maps-key).

The built-in Bing source only works with a Bing Maps key, not an Azure Maps one.
To use Azure Maps imagery, add it as a [custom source](#use-another-tile-server)
with a **Max Zoom** of 19 and this address:

```
https://atlas.microsoft.com/map/tile?api-version=2024-04-01&tilesetId=microsoft.imagery&zoom={z}&x={x}&y={y}&subscription-key=<your key>
```

## Use another tile server

Any server that offers image tiles in the usual web map layout (also called XYZ
or slippy map tiles) works.

1. Set **Source** to `Custom WMTS Source...`.
2. Enter the server's address in **Base URL**, with `{level}`, `{x}`, and `{y}`
   where the tile's zoom level, column, and row go. `{z}` works in place of
   `{level}`.
3. Set **Max Zoom** to the highest level the server has.
4. Click **Save...** and give the source a name.
5. Click **Test** to request one tile and see the server's response.
6. Save the Mapviz config. Custom sources belong to the config they were saved
   in.

For example, Carto has other styles, such as `dark_all`, `light_all`, and
`voyager_nolabels`, that use the same key as the built-in source:

```
https://basemaps.cartocdn.com/rastertiles/dark_all/{z}/{x}/{y}.png?key=<your key>
```

In a config file, a custom source looks like this:

```yaml
config:
  custom_sources:
    - name: Carto dark
      type: wmts
      base_url: https://basemaps.cartocdn.com/rastertiles/dark_all/{z}/{x}/{y}.png?key=<your key>
      max_zoom: 18
  source: Carto dark
```

These don't work:

- **Vector tiles**, whose address usually ends in `style.json`, `.pbf`, or
  `.mvt`. Look for the provider's *raster* tiles.
- **Servers that number rows from the bottom** (TMS). The tiles load, but in the
  wrong places.
- **WMS servers**, which take a bounding box instead of a tile's row and column.

## Work without a connection

Mapviz keeps recently downloaded tiles in `~/.cache/mapviz/tile_map/tiles`
(`~/Library/Caches/mapviz/tile_map/tiles` on macOS). That covers a short outage
in an area you've just looked at, but it's limited to 50 MB, and old tiles are
dropped to make room for new ones.

For field work, put the tiles on disk instead:

- [Local `tile_map` imagery]({{ site.baseurl }}/guides/local_tile_map_imagery) makes
  tiles that this display reads from a `file://` address.
- [Setting up Multi-Res Image]({{ site.baseurl }}/guides/multires_image_setup) makes
  a tile set for the `multires_image` display.

Terrain shading and contour lines can also come from local files. See *Offline
elevation datasets* on the [Tile Map]({{ site.baseurl }}/plugins/tile_map/)
page.

## If the map doesn't appear

The display's status line usually says why.

| You see | Cause and fix |
|:-|:-|
| `No transform between wgs84 and ...` | Mapviz has no origin, or the fixed frame isn't connected to it. Check that `ros2 topic echo --once /local_xy_origin` prints a position, and that **Fixed Frame** is its `frame_id` or is connected to it in TF. |
| `API KEY REQUIRED` across the map | The Carto key is missing or wrong. Paste it again and click **Save**. |
| `Unsaved changes: click Save to apply them` | An edited key, address, or zoom level isn't used until you click **Save**. |
| `Tile request failed: ...` | The server refused the request or couldn't be reached. Click **Test** for its response. After an outage, missing tiles load by themselves within a minute or so. |
| The map turns blurry or disappears when you zoom in | The server doesn't have tiles that detailed. If the status also says `Tile request failed`, **Max Zoom** is higher than the server supports; lower it for a custom source. |
| Status is `OK`, but the canvas is empty | The view may be far from the origin, or another display may be covering the map. Drag the map to the top of the display list so that it's drawn first. |
| Old tiles after a server's map changed | Click **Reset Cache**. |

For every setting, including 2.5D rendering and contour lines, see the
[Tile Map]({{ site.baseurl }}/plugins/tile_map/) page.
