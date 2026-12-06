#include "calibration/calibrate.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace calibration {
    namespace {
        constexpr int kFloorRounds = 10;

        Check at_least(const std::string &name, double value, double limit)
        {
            return Check{name, value, limit, true};
        }

        Check at_most(const std::string &name, double value, double limit)
        {
            return Check{name, value, limit, false};
        }

        // every point moved range_offset back towards the lidar, as preprocessor does; a point
        // closer than the offset is dropped.
        std::vector<Eigen::Vector3d>
        without_range_offset(const std::vector<Eigen::Vector3d> &points, double range_offset)
        {
            std::vector<Eigen::Vector3d> shortened;
            shortened.reserve(points.size());
            for (const Eigen::Vector3d &point : points) {
                const double range = point.norm();
                if (range > range_offset) {
                    shortened.push_back(point * (1.0 - range_offset / range));
                }
            }
            return shortened;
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
        result.lidar_to_base_link = fit_rigid(data.lidar_points, data.base_link_points);
        result.scans = data.scans;
        const auto floor = find_floor(data.floor_points);
        if (!floor) {
            throw std::runtime_error("no floor 0.2 to 0.7 m from the lidar: stand the robot on a flat floor");
        }
        result.floor = *floor;
        // the offset bends the floor into a bowl, seen from one side only, so its plane tilts and the
        // offset measured along that tilt is short: alternate the two until both settle
        Plane bowl_middle = *floor;
        std::optional<Plane> flat_floor;
        for (int round = 0; round < kFloorRounds; ++round) {
            result.range = fit_range_offset(data.floor_points, bowl_middle);
            flat_floor = find_floor(without_range_offset(data.floor_points, result.range.offset));
            if (!flat_floor) {
                throw std::runtime_error("no floor left after taking out the range offset");
            }
            bowl_middle = *flat_floor;
            bowl_middle.distance += result.range.offset / 2.0;  // the bowl spans distance to distance + offset
        }
        const Eigen::Vector3d floor_up_in_base_link = result.lidar_to_base_link.rotation * flat_floor->normal;
        result.stance_tilt_deg = angle_between_directions_deg(floor_up_in_base_link, Eigen::Vector3d::UnitZ());

        // 2. Body IMU, robot still. A scale and not a bias: standing still shows only the reading
        // along gravity, which cannot tell the two apart, and Point-LIO's own acc_norm is a scale too.
        result.body_gyro_bias = mean_and_std(data.still_body_gyro);
        result.body_accel = mean_and_std(data.still_body_accel);
        result.accel_scale = kGravity / result.body_accel.mean.norm();
        result.floor_gravity_tilt_deg = angle_between_directions_deg(floor_up_in_base_link, result.body_accel.mean);

        // 3. Checks.
        result.checks = {
            at_most(
                "stillness (body gyroscope std), rad/s", result.body_gyro_bias.std_dev.maxCoeff(),
                limits.max_still_noise),
            at_most("body accel_scale error", std::abs(result.accel_scale - 1.0), limits.max_accel_scale_error),
            at_least(
                "matched lidar points", static_cast<double>(result.lidar_to_base_link.samples),
                limits.min_matched_points),
            at_most(
                "lidar_to_base_link error rms, mm", result.lidar_to_base_link.rms * 1000.0, limits.max_mount_error_mm),
            at_most("floor against gravity, deg", result.floor_gravity_tilt_deg, limits.max_floor_gravity_tilt_deg),
        };
        return result;
    }
}
