#pragma once

#include "calibration/buffer.hpp"
#include "calibration/fitting.hpp"
#include "calibration/floor.hpp"
#include "calibration/imu_fit.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace calibration {
    // quality limits. A result outside its limit fails its check, and a failed calibration writes
    // no parameter file. Defaults: our Go2 on 2026-10-13 (value in brackets) with a wide margin.
    struct Limits {
        double min_matched_points = 1000.0;  // lidar points paired with their copy (151577)
        double max_mount_error_mm = 1.0;     // lidar_to_body error rms: the firmware's own copy (0.000)
        double max_floor_tilt_deg = 2.0;     // floor normal after lidar_to_body against +z (0.75)
        double max_still_noise = 0.02;  // stillness: largest std of the body gyroscope, rad/s (0.010 on 2026-10-19)
        double max_accel_scale_error = 0.1;  // |accel_scale - 1| of the body IMU (0.04 on 2026-10-19)
        double max_body_tilt_deg = 5.0;      // body IMU gravity against +z, robot standing (1.2 on 2026-10-19)
    };

    // What Point-LIO takes as g (G_m_s2 in its common_lib.h): accel_scale makes the still body
    // accelerometer read exactly this.
    constexpr double kGravity = 9.81;

    // one quality check: value against limit.
    struct Check {
        std::string name;
        double value = 0.0;
        double limit = 0.0;
        bool at_least = false;  // true: value >= limit passes; false: value <= limit passes

        bool passed() const;
    };

    struct Calibration {
        // lidar mount, robot still: /utlidar/cloud against /utlidar/cloud_base. p_body = R p_lidar + t.
        RigidFit lidar_to_body;
        std::size_t scans = 0;
        Plane floor;                   // lidar frame, found with the range offset still in it
        double stance_tilt_deg = 0.0;  // floor normal after lidar_to_body, against +z
        RangeOffset range;             // lidar range error, from the bending of the floor

        // body IMU of /sportmodestate, robot still: the IMU go2_preprocessor gives Point-LIO. Its
        // axes are the body axes, so it needs no rotation.
        VectorStats body_gyro_bias;  // rad/s
        VectorStats body_accel;      // m/s^2: gravity's reaction, plus the robot's stance tilt
        double accel_scale = 1.0;    // kGravity / |body_accel.mean|
        double body_tilt_deg = 0.0;  // body_accel.mean against +z
        // floor normal after lidar_to_body, against body_accel.mean: the tilt the map floor starts
        // with, since Point-LIO levels the map by this gravity
        double floor_gravity_tilt_deg = 0.0;

        std::vector<Check> checks;

        bool passed() const;  // every check passed
    };

    /// The whole calibration from the buffer's data: lidar mount and floor, range offset, body IMU
    /// bias and scale, then the checks against `limits`. Throws std::runtime_error naming what is
    /// missing: no matched lidar point, no floor, no still sample of the body IMU.
    Calibration calibrate(const CalibrationData &data, const Limits &limits = Limits{});
}
