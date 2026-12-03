#pragma once

#include <Eigen/Core>

namespace preprocessor {
    // one IMU reading, in the axes of the frame it is published in.
    struct ImuSample {
        Eigen::Vector3f gyro = Eigen::Vector3f::Zero();   // rad/s
        Eigen::Vector3f accel = Eigen::Vector3f::Zero();  // m/s^2
    };

    // what calibration measures for an IMU whose axes are already the base axes, so no rotation.
    struct ImuCalibration {
        Eigen::Vector3f gyro_bias = Eigen::Vector3f::Zero();  // rad/s
        float accel_scale = 1.0F;  // makes the still accelerometer read 9.81 m/s^2, Point-LIO's g
    };

    // subtracts the gyro bias and multiplies the accel by the scale. Standing still only shows the
    // accel along gravity, where a scale and a bias look the same, so calibration measures a scale.
    ImuSample correct(const ImuSample &sample, const ImuCalibration &calibration);
}
