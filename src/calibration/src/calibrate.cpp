#include "calibration/calibrate.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace calibration {
    namespace {
        Check at_least(const std::string &name, double value, double limit)
        {
            return Check{name, value, limit, true};
        }

        Check at_most(const std::string &name, double value, double limit)
        {
            return Check{name, value, limit, false};
        }
    }  // namespace

    bool Check::passed() const
    {
        return at_least ? value >= limit : value <= limit;
    }

    bool Calibration::passed() const
    {
        return std::all_of(checks.begin(), checks.end(), [](const Check &check) { return check.passed(); });
    }

    Calibration calibrate(const CalibrationData &data, const Limits &limits)
    {
        if (data.lidar_points.size() < 3) {
            throw std::runtime_error("no /utlidar/cloud point matched /utlidar/cloud_base while the robot stood still");
        }
        if (data.still_body_gyro.empty()) {
            throw std::runtime_error("no /sportmodestate sample while the robot stood still");
        }

        Calibration result;

        // 1. lidar mount, and the floor as an independent check of it.
        result.lidar_to_body = fit_rigid(data.lidar_points, data.body_points);
        result.scans = data.scans;
        const auto floor = find_floor(data.floor_points);
        if (!floor) {
            throw std::runtime_error("no floor 0.2 to 0.7 m from the lidar: stand the robot on a flat floor");
        }
        result.floor = *floor;
        const Eigen::Vector3d floor_up_in_body = result.lidar_to_body.rotation * floor->normal;
        result.stance_tilt_deg = angle_between_directions_deg(floor_up_in_body, Eigen::Vector3d::UnitZ());
        result.range = fit_range_offset(data.floor_points, *floor);

        // 2. Body IMU, robot still. A scale and not a bias: standing still shows only the reading
        // along gravity, which cannot tell the two apart, and Point-LIO's own acc_norm is a scale too.
        result.body_gyro_bias = mean_and_std(data.still_body_gyro);
        result.body_accel = mean_and_std(data.still_body_accel);
        result.accel_scale = kGravity / result.body_accel.mean.norm();
        result.body_tilt_deg = angle_between_directions_deg(result.body_accel.mean, Eigen::Vector3d::UnitZ());
        result.floor_gravity_tilt_deg = angle_between_directions_deg(floor_up_in_body, result.body_accel.mean);

        // 3. Checks.
        result.checks = {
            at_most(
                "stillness (body gyroscope std), rad/s", result.body_gyro_bias.std_dev.maxCoeff(),
                limits.max_still_noise),
            at_most("body accel_scale error", std::abs(result.accel_scale - 1.0), limits.max_accel_scale_error),
            at_most("body gravity tilt, deg", result.body_tilt_deg, limits.max_body_tilt_deg),
            at_least(
                "matched lidar points", static_cast<double>(result.lidar_to_body.samples), limits.min_matched_points),
            at_most("lidar_to_body error rms, mm", result.lidar_to_body.rms * 1000.0, limits.max_mount_error_mm),
            at_most("stance tilt after lidar_to_body, deg", result.stance_tilt_deg, limits.max_floor_tilt_deg),
        };
        return result;
    }
}
