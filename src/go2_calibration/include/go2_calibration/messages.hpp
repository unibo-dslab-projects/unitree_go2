#pragma once

#include "go2_calibration/buffer.hpp"

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <unitree_go/msg/sport_mode_state.hpp>

namespace go2_calibration {
    // The topics both sources use. ROS parameters of the node (topics.*), so another setup can
    // rename them; the message types are the Go2's.
    struct Topics {
        std::string cloud = "/utlidar/cloud";            // sensor_msgs/PointCloud2, lidar frame
        std::string cloud_base = "/utlidar/cloud_base";  // sensor_msgs/PointCloud2, the same points, body frame
        std::string body_state = "/sportmodestate";      // unitree_go/SportModeState, the body IMU
        std::string phase = "/calibration/phase";        // std_msgs/String, the current phase name
    };

    std::int64_t to_nanoseconds(const builtin_interfaces::msg::Time &stamp);

    // The points of a cloud with their key (time, intensity, ring); points that are not finite are
    // dropped. Throws std::runtime_error if the cloud lacks one of those fields.
    std::vector<ScanPoint> to_scan_points(const sensor_msgs::msg::PointCloud2 &cloud);

    // The body gyroscope, rad/s, body frame.
    Eigen::Vector3d body_gyro(const unitree_go::msg::SportModeState &state);

    // The body accelerometer, m/s^2, body frame: about +9.4 on z when the robot stands level.
    Eigen::Vector3d body_accel(const unitree_go::msg::SportModeState &state);
}
