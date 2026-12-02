# LiDAR driver fix (seyond_mapping)

`seyond_pointcloud_node.cpp` from the Pi's LiDAR workspace
(`~/lidar/inno-lidar-sdk/ros2_mapping_ws/src/seyond_mapping/src/`), which publishes the
Seyond D1R point cloud on `/seyond/points` and is the driver the Nav2 stack uses on the Pi.

**Bug:** it crashed on every start with `double free or corruption (!prev)`. `publish()` counted
the points in one pass and copied them in a second; float rounding of `x*x + y*y + z*z` in a
different axis order made the two passes disagree for points at the range limits, so it wrote
past the end of the cloud buffer.

**Fix:** a single pass. The cloud is sized for every item, the points that pass the filter are
written, then it is shrunk to the number written (range computed in double precision).

To apply on another Pi, copy this file over the original and rebuild:
`cd ~/lidar/inno-lidar-sdk/ros2_mapping_ws && colcon build --packages-select seyond_mapping`
