#pragma once

#include "preprocessor/core/imu.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>

namespace preprocessor {
    // everything calibration writes in its parameter file.
    // convention: p_base_link = R * p_sensor + t. Body frame: x forward, y left, z up.
    struct SensorCalibration {
        Eigen::Isometry3f lidar_to_base_link = Eigen::Isometry3f::Identity();  // translation in m
        ImuCalibration body_imu;    // the IMU of /sportmodestate, already in the base axes
        float range_offset = 0.0F;  // m, subtracted from every lidar range (they read too long)
    };

    // turns the 9 numbers of a rotation parameter, row-major as calibration writes them,
    // into a matrix. Throws std::invalid_argument unless there are 9 values forming a rotation
    // (no stretch, no mirror).
    Eigen::Matrix3f rotation_from_parameter(const std::vector<double> &values);

    // turns the 3 numbers of a vector parameter into a vector.
    // Throws std::invalid_argument unless there are exactly 3 values.
    Eigen::Vector3f vector_from_parameter(const std::vector<double> &values);
}
