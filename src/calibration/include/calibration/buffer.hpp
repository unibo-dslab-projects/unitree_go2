#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include <Eigen/Core>

namespace calibration {
    // time, intensity and ring of a lidar point, used as key for lidar-base_link match
    using PointKey = std::tuple<std::uint32_t, std::uint32_t, std::uint16_t>;

    struct ScanPoint {
        PointKey key;
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
    };

    struct CalibrationData {
        std::vector<Eigen::Vector3d> lidar_points;      // /utlidar/cloud points that have a copy, lidar frame
        std::vector<Eigen::Vector3d> base_link_points;  // their copies in /utlidar/cloud_base, base_link frame
        std::vector<Eigen::Vector3d>
            floor_points;       // every point of those scans, lidar frame -> needed to find the floor
        std::size_t scans = 0;  // scans matched with their copy
        std::vector<Eigen::Vector3d> still_body_gyro;   // /sportmodestate, base_link frame, rad/s
        std::vector<Eigen::Vector3d> still_body_accel;  // /sportmodestate, base_link frame, m/s^2
    };

    class CalibrationBuffer {
    public:
        // keeps at most max_scans matched scans
        explicit CalibrationBuffer(std::size_t max_scans = 100);
        // the live source repeats the current phase at 50 Hz: only a change of name counts.
        void set_phase(const std::string &phase_name);

        // /sportmodestate imu_state; only the samples of the still phase are kept.
        void add_body_imu(const Eigen::Vector3d &gyro, const Eigen::Vector3d &accel);
        // a scan of /utlidar/cloud (body_frame false) or of /utlidar/cloud_base (true). The two
        // copies of a scan share stamp_ns; the second one to arrive matches them.
        void add_scan(std::int64_t stamp_ns, const std::vector<ScanPoint> &points, bool body_frame);

        // True while add_scan() would keep a scan: lets a source skip converting the rest.
        bool wants_scans() const;

        const CalibrationData &data() const;

    private:
        void match(const std::vector<ScanPoint> &lidar, const std::vector<ScanPoint> &base_link);

        std::size_t max_scans_;
        std::string phase_;
        bool is_still_ = false;  // only the "still" phase feeds the fits
        CalibrationData data_;
        // Scans waiting for their copy, by stamp; cleared on every phase change.
        std::map<std::int64_t, std::vector<ScanPoint>> waiting_lidar_;
        std::map<std::int64_t, std::vector<ScanPoint>> waiting_body_;
    };
}
