#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace go2_calibration {
    struct RigidFit {
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        Eigen::Vector3d translation = Eigen::Vector3d::Zero();
        double rms = 0.0;        // metres
        double max_error = 0.0;  // metres
        std::size_t samples = 0;
    };

    // Rotation and translation that best map every `from` point onto its `to` point
    // (to = R * from + t). Throws std::invalid_argument if the sizes differ or there are fewer
    // than 3 pairs.
    RigidFit fit_rigid(const std::vector<Eigen::Vector3d> &from, const std::vector<Eigen::Vector3d> &to);

    // Angle of the rotation that takes a onto b, in degrees.
    double angle_between_deg(const Eigen::Matrix3d &a, const Eigen::Matrix3d &b);
}
