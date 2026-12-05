#pragma once

#include "accumulator/core/voxel_map.hpp"

#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

namespace accumulator {
    // points that are not finite are dropped: the voxel map expects finite points
    std::vector<Point> from_message(const sensor_msgs::msg::PointCloud2 &message);
    sensor_msgs::msg::PointCloud2 to_message(const std::vector<Voxel> &voxels, const std_msgs::msg::Header &header);
}
