#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace go2_calibration {
    struct VectorStats {
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        Eigen::Vector3d std_dev = Eigen::Vector3d::Zero();
        std::size_t samples = 0;
    };

    // Mean and population standard deviation of every axis; zeros for no values.
    VectorStats mean_and_std(const std::vector<Eigen::Vector3d> &values);
}
