#pragma once

#include "preprocessor/core/cloud.hpp"

#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

namespace preprocessor {
    std::vector<Point> from_message(const sensor_msgs::msg::PointCloud2 &message);
    // header is copied as given: the caller sets the frame of the points.
    sensor_msgs::msg::PointCloud2 to_message(const std::vector<Point> &points, const std_msgs::msg::Header &header);
}
