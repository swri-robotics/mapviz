---
title: "Textured Marker"
description: "Projects `marti_visualization_msgs/TexturedMarker` and `marti_visualization_msgs/TexturedMarkerArray` messages into the scene."
image: ""
details: |
  Textured markers follow the same general approach as standard markers, but map dense image data onto a quad projected into the scene.
parameters:
  - name: "Topic"
    description: "The `marti_visualization_msgs/TexturedMarker` or `marti_visualization_msgs/TexturedMarkerArray` topic."
  - name: "Alpha"
    description: "Opacity of the textured markers. It applies on top of the `alpha` of each marker, so a marker whose publisher leaves that at 0 can't be seen; the status says so."
  - name: "Clear All Markers"
    description: "Removes all currently cached textured markers from the display."
---
