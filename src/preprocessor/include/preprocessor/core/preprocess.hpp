#pragma once

#include <vector>

#include <Eigen/Geometry>

#include "preprocessor/core/cloud.hpp"

namespace preprocessor {
    // turns every point from the lidar frame (utlidar_lidar) into the body frame
    // (x forward, y left, z up): p_body = R * p_lidar + t, with `transform`
    // = SensorCalibration::lidar_to_body.
    void lidar_to_body(std::vector<Point> &points, const Eigen::Isometry3f &transform);

    // every lidar range reads `offset` m too long: moves each point back towards the lidar by that
    // much, in the lidar frame. drops points at or inside the offset, no valid range is left.
    void shorten_ranges(std::vector<Point> &points, float offset);

    // returns the points outside the box, in their original order.
    std::vector<Point> remove_robot_points(const std::vector<Point> &points, const Box &box);

    // full lidar step: shorten_ranges, lidar_to_body, then removes the points inside robot_body,
    // where the lidar sees the robot's own back. the box is defined in the body
    // frame, so the order matters. range_offset 0 leaves the ranges as they are.
    void preprocess_cloud(
        std::vector<Point> &points, const Eigen::Isometry3f &lidar_to_body, const Box &robot_body,
        float range_offset = 0.0F);
}
