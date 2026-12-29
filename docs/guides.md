---
layout: default
title: Guides
nav_order: 4
has_children: true
---

# Guides
{: .no_toc }

| Title | Description |
|:- |:- |
| [Try Mapviz with a simulated car]({{ site.baseurl }}/guides/example_car) | Start here: a simulated car with a TF tree, GPS, and lidar, and how to show them on a map. |
| [Writing a plugin]({{ site.baseurl }}/guides/writing_a_plugin) | How to create a custom Mapviz display plugin in a separate package, including the GUI/ROS threading model. |
| [Setting up the Tile Map]({{ site.baseurl }}/guides/tile_map_setup) | How to show online maps and satellite imagery with the `tile_map` display: sources, API keys, setting your location, and other tile servers. |
| [Setting up Multi-Res Image]({{ site.baseurl }}/guides/multires_image_setup) | How to turn a GeoTIFF into a tile set for the `multires_image` display and load it for the current position. |
| [Local tile_map imagery]({{ site.baseurl }}/guides/local_tile_map_imagery) | How to wrangle data to the correct format and direct mapviz's `tile_map` plugin to use it from local storage. |
| [Geospatial Imagery From USGS Earth Explorer]({{ site.baseurl }}/guides/imagery_usgs_earth_explorer) | An example of how to get imagery that could be used as a source for local `tile_map` imagery. Provided for reference only. |
