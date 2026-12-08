#pragma once

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "preprocessor/core/cloud.hpp"

// Every step takes the points by value and returns them changed: the caller keeps its own copy
// unless it hands it over with std::move, and then no step allocates.
namespace preprocessor {
    // turns every point from the lidar frame (utlidar_lidar) into the base_link frame
    // (x forward, y left, z up): p_base_link = R * p_lidar + t, with `transform`
    // = SensorCalibration::lidar_to_base_link.
    std::vector<Point> lidar_to_base_link(std::vector<Point> points, const Eigen::Isometry3f &transform);

    // every lidar range reads `offset` m too long: moves each point back towards the lidar by that
    // much, in the lidar frame. drops points at or inside the offset, no valid range is left.
    std::vector<Point> shorten_ranges(std::vector<Point> points, float offset);

    // which points count as far floor, in the base_link frame.
    struct FarFloor {
        float distance;  // m, measured flat (x, y) from the lidar
        float max_z;     // m; a point below it counts as floor
    };

    // drops every point below far_floor.max_z that lies more than far_floor.distance from the lidar,
    // measured flat. the lidar reads the far floor too low, and Point-LIO then bends the map downwards
    // along the walk. walls, and the base of a glass wall seen from close by, stay.
    std::vector<Point>
    drop_far_floor(std::vector<Point> points, const Eigen::Vector3f &lidar_position, const FarFloor &far_floor);

    // full lidar step: shorten_ranges, then lidar_to_base_link, then drop_far_floor. the offset is
    // measured along each ray from the lidar centre, so it must run before the turn. range_offset 0
    // leaves the ranges as they are.
    std::vector<Point> preprocess_cloud(
        std::vector<Point> points, const Eigen::Isometry3f &lidar_to_base_link, float range_offset,
        const FarFloor &far_floor);
}
