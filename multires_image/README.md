# multires_image

Geo-referenced multi-resolution image tile visualization for [Mapviz](https://swri-robotics.github.io/mapviz/).

This package provides:
- The `multires_image` Mapviz display plugin for rendering `.geo` multi-resolution image tilesets.
- `mapviz_tile_loader`: Automatically discovers `.geo` tilesets on disk and loads the one covering the current GPS or `local_xy_origin` position into Mapviz.
- `multires_view_node`: Standalone viewer for inspecting a `.geo` tileset outside of Mapviz.

## Documentation

- [Multi-Res Image plugin reference](https://swri-robotics.github.io/mapviz/plugins/multires_image/)
- [Multi-resolution image tools](https://swri-robotics.github.io/mapviz/usage/#multi-resolution-image-tools)
- [Repository README](../README.md)
