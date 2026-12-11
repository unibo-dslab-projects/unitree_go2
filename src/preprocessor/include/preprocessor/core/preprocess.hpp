#pragma once

#include <vector>

#include <Eigen/Geometry>

#include "preprocessor/core/cloud.hpp"

// Every step takes the points by value and returns them changed: the caller keeps its own copy
// unless it hands it over with std::move, and then no step allocates.
namespace preprocessor {
    // turns every point from the lidar frame (utlidar_lidar) into the base_link frame
    // (x forward, y left, z up): p_base_link = R * p_lidar + t, with `transform`
    // = SensorCalibration::lidar_to_base_link.
    std::vector<Point> lidar_to_base_link(std::vector<Point> points, const Eigen::Isometry3f &transform);
}
