---
title: Setting up Multi-Res Image
parent: Guides
nav_order: 2
has_children: false
---

# Setting up the Multi-Res Image display
{: .no_toc }

The `multires_image` display draws one large georeferenced image, such as aerial
imagery of a test site, from files on disk. The image is cut into small tiles at
several resolutions, so Mapviz only loads the part and detail you're looking at.

It never uses the network. For online maps, or to compare the two displays, see
[Setting up the Tile Map]({{ site.baseurl }}/guides/tile_map_setup).

1. TOC
{:toc}

## What you need

Before you build a tile set and load it in Mapviz, gather the following
prerequisites:

- A georeferenced image, such as a GeoTIFF. For one way to get imagery, see
  [Geospatial Imagery from USGS Earth Explorer]({{ site.baseurl }}/guides/imagery_usgs_earth_explorer).
- An origin on `/local_xy_origin`, so that Mapviz can place the image. See
  [Set the origin to your location]({{ site.baseurl }}/guides/tile_map_setup/#set-the-origin-to-your-location).
- The display and GDAL to make the tiles:

  ```bash
  sudo apt install ros-$ROS_DISTRO-multires-image python3-gdal
  ```

## Make a tile set

Save this script as `make_tile_set.py`. It works on 8-bit color or grayscale
images in any format and coordinate system that GDAL reads.

```python
#!/usr/bin/env python3
"""Cut a georeferenced image into a tile set for multires_image."""
import math
import os
import sys

from osgeo import gdal

TILE_SIZE = 512

gdal.UseExceptions()
gdal.SetConfigOption('GDAL_PAM_ENABLED', 'NO')  # no .aux.xml files

if len(sys.argv) != 4:
    sys.exit('usage: make_tile_set.py IMAGE OUTPUT_DIRECTORY NAME')
source, output, name = sys.argv[1:]

# Longitude and latitude, with north up.
image = gdal.Warp('', source, format='VRT', dstSRS='EPSG:4326', resampleAlg='bilinear')
width, height = image.RasterXSize, image.RasterYSize
# JPEG has no transparency, so leave out an alpha band.
bands = [1, 2, 3] if image.RasterCount >= 3 else [1]

# Layer 0 has the full resolution.  Each layer after it has half as much, up to
# the first one that fits in a single tile.
layer = 0
while True:
    columns = math.ceil(width / 2 ** layer)
    rows = math.ceil(height / 2 ** layer)
    print(f'layer {layer}: {columns} x {rows} pixels')
    directory = os.path.join(output, name, f'layer{layer}')
    os.makedirs(directory, exist_ok=True)
    scaled = gdal.Translate(
        '', image, format='VRT', width=columns, height=rows, bandList=bands,
        resampleAlg='average')
    for row in range(math.ceil(rows / TILE_SIZE)):
        for column in range(math.ceil(columns / TILE_SIZE)):
            x, y = column * TILE_SIZE, row * TILE_SIZE
            gdal.Translate(
                os.path.join(directory, f'tile{row:05d}x{column:05d}.jpg'), scaled,
                format='JPEG',
                srcWin=[x, y, min(TILE_SIZE, columns - x), min(TILE_SIZE, rows - y)])
    if max(columns, rows) <= TILE_SIZE:
        break
    layer += 1

left, x_size, _, top, _, y_size = image.GetGeoTransform()
with open(os.path.join(output, f'{name}.geo'), 'w') as geo:
    geo.write(f"""\
image_path: {name}
image_width: {width}
image_height: {height}
tile_size: {TILE_SIZE}
extension: jpg
datum: wgs84
projection: wgs84
tiepoints:
""")
    for x, y in ((0, 0), (width, 0), (0, height), (width, height)):
        geo.write(f'  - point: [{x}, {y}, {left + x * x_size!r}, {top + y * y_size!r}]\n')
```

Then run it on your image. `~/.map_tiles` is where the example launch file for
[`mapviz_tile_loader`](#load-imagery-for-the-current-position) looks for tile
sets.

```bash
python3 make_tile_set.py imagery.tif ~/.map_tiles my_site
```

Any area that the image doesn't cover, such as corners left by straightening it
to north, is black.

If the imagery came as several files, join them first, and use `imagery.vrt` in
place of `imagery.tif`:

```bash
gdalbuildvrt imagery.vrt *.tif
```

(`gdalbuildvrt` is in the `gdal-bin` package.)

## Show it in Mapviz

Follow these steps to load the generated `.geo` file in Mapviz:

1. Start Mapviz with an origin near the image. For example, edit the location in
   a copy of `mapviz.launch.py`, then launch it.
2. Set **Fixed Frame** to the origin's frame, which is `map` in that launch
   file.
3. Click **Add** and choose `multires_image`.
4. Click **Browse** next to **Geo File** and choose `~/.map_tiles/my_site.geo`.
   If the file dialog hides folders whose names start with a dot, type the path
   there.
5. Optional: If the image is a little off from your other data, adjust
   **X (East) offset** and **Y (North) offset**, which are in meters.

![The multires_image display showing aerial imagery]({{ site.baseurl | append: '/assets/images/' }}multires-image-setup.jpg)

In a config file, the display looks like this. A relative `path` starts from the
config file's folder, so you can keep the two together.

```yaml
displays:
  - type: mapviz_plugins/multires_image
    name: my site
    config:
      path: my_site.geo
      offset_x: 0
      offset_y: 0
```

## Load imagery for the current position

If you have tile sets for several sites, `mapviz_tile_loader` picks the one that
covers your position and loads it into Mapviz for you. If none covers it, it
picks the one whose center is closest. If several do, it picks the largest.

Put the `.geo` files in `~/.map_tiles`, or in a folder directly inside it, and
run:

```bash
ros2 launch multires_image mapviz_tile_loader.launch.py
```

This launch file is an example that also starts Mapviz and an origin at
Southwest Research Institute, whose frame is `far_field`. To use it for your own
sites, copy it and change the origin and `base_directory`. Set **Fixed Frame**
to `far_field`, or change `local_xy_frame`.

It chooses the tile set from the origin, and again if the origin changes. To
follow the vehicle instead, set `use_local_xy` to `false` and give the node a
position on `gps` (`gps_msgs/GPSFix`) or `gnss_fix` (`gps_msgs/GNSSFix`).

The node reads the `.geo` files when it starts, so restart it after you add one.
All its parameters are listed on the
[Usage]({{ site.baseurl }}/usage/#mapviz_tile_loader) page.

## The tile set format

You only need this to make tile sets with your own tools.

```
~/.map_tiles/
├── my_site.geo
└── my_site/
    ├── layer0/                  full resolution
    │   ├── tile00000x00000.jpg  row 0, column 0
    │   ├── tile00000x00001.jpg  row 0, column 1
    │   └── ...
    ├── layer1/                  half resolution
    │   └── ...
    ├── layer2/                  quarter resolution
    │   └── ...
    └── layer3/                  the whole image in one tile
        └── tile00000x00000.jpg
```

- File names have the row first, then the column, with five digits each. Row 0
  is at the top, and column 0 at the left.
- Each layer is half the size of the one before, rounded up. The last layer is
  the first one that fits in a single tile.
- Every tile must exist, even where the image has no data. If one is missing,
  the tile set doesn't load.
- The last tile of a row or column has only the pixels that are left. Don't pad
  it to the full tile size, or its imagery is squeezed.

The `.geo` file is YAML:

```yaml
image_path: my_site
image_width: 3116
image_height: 2700
tile_size: 512
extension: jpg
datum: wgs84
projection: wgs84
tiepoints:
  - point: [0, 0, -98.63, 29.463]
  - point: [3116, 0, -98.60, 29.463]
  - point: [0, 2700, -98.63, 29.437]
  - point: [3116, 2700, -98.60, 29.437]
```

| Key | Description |
|:-|:-|
| `image_path` | The folder with the layers. A relative path starts from the `.geo` file's folder. |
| `image_width`, `image_height` | Size of the full-resolution image, in pixels. |
| `tile_size` | Width and height of a tile, in pixels. |
| `extension` | File name extension of the tiles. Optional; the default is `jpg`. |
| `datum` | Required, but not used. Write `wgs84`. |
| `projection` | Coordinates of the tie points: `wgs84` (or `geographic`) for longitude and latitude in degrees, or `utm` for meters. Any other value is used as the name of a TF frame. |
| `tiepoints` | At least three pixels whose position is known, not all in one line. Each `point` is `[column, row, x, y]`. In `wgs84`, x is the **longitude** and y is the **latitude**. |
| `pixel_scale` | `[x, y]` size of a pixel, to use with a single tie point. The y size is negative when row 0 is north. `mapviz_tile_loader` doesn't read this and skips the file. |
| `utm_zone`, `utm_band` | The zone's number and letter, such as `14` and `R`. `mapviz_tile_loader` needs them when `projection` is `utm`. |

With `utm`, the display uses the UTM zone of the origin and ignores `utm_zone`.
Use `wgs84` for an image that is in another zone.

## If the image doesn't appear

Check the display's status line and terminal output to diagnose loading or
transform problems.

| You see | Cause and fix |
|:-|:-|
| `Failed to load image` | The `.geo` file has a mistake, or a layer or tile is missing. The terminal that Mapviz runs in says which key is missing, or `Missing expected tiles`. |
| `Failed transform from ... to ...` | Mapviz has no origin, or the fixed frame isn't connected to it. See [Tile Map's help]({{ site.baseurl }}/guides/tile_map_setup/#if-the-map-doesnt-appear) for how to check. |
| Status is `OK`, but the canvas is empty | The view may be far from the image. Check that the origin is near it, and that the tie points have the longitude before the latitude. |
| The image is upside down or mirrored | The tie points' rows or columns are switched. Row 0 is the top of the image. |
| `mapviz_tile_loader` keeps saying `waiting for service` | Mapviz isn't running, or its `add_mapviz_display` service has another name or namespace. |
| `mapviz_tile_loader` skips a file | Its log gives the reason, just after `Parsing ...` for that file. |
