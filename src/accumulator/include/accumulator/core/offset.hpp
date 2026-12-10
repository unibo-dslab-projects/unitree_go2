#pragma once

#include "trajectory.hpp"
#include "voxel_map.hpp"

namespace accumulator {
    const float range_offset_mm = 128.0;
    // lidar centre in the robot frame (base_link), metres: fixed by the mount
    const Point lidar_in_base_link{0.2822F, 0.0F, 0.0F};

    // apply the offset to the point by scaling the ray between center and point
    Point apply_offset(Point center, Point point_scan);

    /// Where the lidar centre was in the map frame when the robot stood at `pose`:
    /// pose position + pose rotation applied to lidar_in_base_link. Metres. The rays start here,
    /// not at the robot origin, so this is the centre apply_offset needs.
    Point lidar_center(const Pose &pose);
}
