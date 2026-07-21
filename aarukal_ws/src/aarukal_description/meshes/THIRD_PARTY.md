# Mesh origin

These meshes are taken unmodified from the PhantomX description by
Generation Robots / HumaRobotics.

- Source: https://github.com/HumaRobotics/phantomx_description
- Commit: `2a94615e6f4ac1bac4f4c69e621765bad28048cc` (2015-07-29)
- Copyright © 2013 Generation Robots
- Licence: Simplified BSD — full text in `LICENSE-phantomx`

# d435.dae

Intel RealSense D435i camera mesh, taken unmodified.

- Source: https://github.com/m-tartari/realsense_gazebo_description
- Commit: `dd9aa3ae1f0331b62a9cdbb2112561ef48e8a85d`
- Copyright © 2017 Intel Corporation
- Licence: Apache 2.0 — full text in `LICENSE-realsense`
- Note: geometry is authored in metres despite the file's own
  `<unit name="millimeter">` tag — verified against real vertex data,
  which spans ~90x25x25mm when read directly as metres, matching the
  real device. No mesh `scale` needed.
