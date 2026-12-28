---
title: "Multi-Res Image"
description: "Projects a geo-referenced multi-resolution image tile map into the scene."
image: "multires2.png"
details: |
  See [Setting up Multi-Res Image](/mapviz/guides/multires_image_setup) for making a tile set from a GeoTIFF, the `.geo` file format, and troubleshooting.

  Point **Geo File** to a `.geo` YAML descriptor referencing the tile directory and geo-reference metadata. For loading multiple `.geo` maps automatically based on vehicle position, see `mapviz_tile_loader` in the [Usage](/mapviz/usage/#multi-resolution-image-tools) guide.
parameters:
  - name: "Geo File"
    description: "Path to the `.geo` file describing the geo-referenced map tiles."
  - name: "X (East) offset"
    description: "Eastward offset applied to the imagery, in meters."
  - name: "Y (North) offset"
    description: "Northward offset applied to the imagery, in meters."
---
