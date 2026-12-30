---
title: "Robot Model"
description: "Renders a URDF robot model in the map scene, as a top-down 2D projection or in 2.5D. Supports box, cylinder, and sphere primitives as well as mesh geometry with diffuse textures and Lambert shading."
details: |
  **2.5D rendering.** Checking *2.5D rendering* draws the model with height instead of as a flat top-down image. The view stays top-down, and each point is shifted up the screen in proportion to its height by the **2.5D Lean** set in the main panel (see [Usage](/mapviz/usage/)). All 2.5D displays use the same lean, so the robot lines up with the Tile Map's 2.5D buildings and trees, and its sides are visible.

  Heights are measured in the robot's root-link frame from the lowest point of the model, so the model rests on the ground; the root link's height in the map frame is ignored. The model is drawn in its URDF default pose; joint states are not applied.

  **Meshes.** Mesh files are drawn as in RViz: positions, rotations and scales inside a file, and the unit that a Collada (`.dae`) file gives, are applied before the URDF's own `scale`. The up axis of a Collada file is ignored. Earlier versions ignored all of these; if a robot is now drawn at the wrong size, check for a `scale` in its URDF that made up for that.

  Put the Robot Model after the Tile Map in the display list. The Tile Map's imagery is drawn flat and covers anything drawn before it. Drawn after it, the robot is hidden by buildings and trees in front of it and covers those behind it. When *Alpha* is below 1, only the model's top surface is blended over the map.
image: "robot_model_25d.png"
parameters:
  - name: "Source"
    description: "Where to read the robot description from: **Topic** (subscribes to a `std_msgs/String` topic, typically `/robot_description`, using transient-local QoS to receive the last-published value immediately) or **File** (loads a URDF directly from a local file path)"
  - name: "Topic / File"
    description: "The topic name or absolute file path, depending on the Source selection"
  - name: "Alpha"
    description: "Overall opacity of the rendered model (0.0 - 1.0)"
  - name: "2.5D rendering"
    description: "Draws the model in 2.5D, using the shared 2.5D Lean from the main panel, instead of as a flat top-down image (off by default; config key: `render_25d`)"
---
