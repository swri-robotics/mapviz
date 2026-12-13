# mapviz

Core package for [Mapviz](https://swri-robotics.github.io/mapviz/), a ROS 2 visualization tool focused on large-scale 2D data with a Qt/OpenGL plugin architecture.

This package provides:
- The standalone `mapviz` application and `rqt` visualization plugin.
- The `mapviz::MapvizPlugin` base class and `pluginlib` interface for writing custom display plugins.
- An example launch file (`mapviz.launch.py`) configured with `swri_transform_util`.

## Documentation

- [Usage and configuration](https://swri-robotics.github.io/mapviz/usage/)
- [Writing a custom plugin](https://swri-robotics.github.io/mapviz/guides/writing_a_plugin)
- [Repository README](../README.md)
