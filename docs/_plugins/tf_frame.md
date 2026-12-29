---
title: "TF Frame"
description: "Projects TF transform history for a frame into the scene, similar to the Odometry plugin."
image: ""
parameters:
  - name: "Frame"
    description: "The TF frame to track."
  - name: "Color"
    description: "The color of the TF path data."
  - name: "Draw Style"
    description: "(lines | points | arrows)"
  - name: "Static Arrow Sizes"
    description: "When checked, draws arrows at a fixed pixel size controlled by the slider instead of scaling with zoom."
  - name: "Position Tolerance"
    description: "Distance threshold in meters for adding new TF points to the buffer. 0 adds one for every message."
  - name: "Buffer Size"
    description: "Maximum number of TF points to keep (0 for unlimited). Use *Clear* to reset the buffer."
---
