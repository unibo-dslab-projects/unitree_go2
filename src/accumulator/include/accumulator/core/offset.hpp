#pragma once

#include "trajectory.hpp"
#include "voxel_map.hpp"

namespace accumulator {
    /// Moves `point_scan` towards `center` by `range_offset_metres` along the ray between them,
    /// since the lidar reads every range that much too long. Intensity is kept. A point within
    /// the offset of the centre comes back unchanged.
    Point apply_offset(const Point center, const Point point_scan, const float range_offset_metres);

    /// Where the lidar centre was in the map frame when the robot stood at `pose`:
    /// pose position + pose rotation applied to `lidar_in_base_link` (the lidar centre in the
    /// robot frame, fixed by the mount). Metres. The rays start here, not at the robot origin,
    /// so this is the centre apply_offset needs.
    Point lidar_center(const Pose &pose, const Point lidar_in_base_link);
}
