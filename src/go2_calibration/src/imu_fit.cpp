#include "go2_calibration/imu_fit.hpp"

namespace go2_calibration {
    VectorStats mean_and_std(const std::vector<Eigen::Vector3d> &values)
    {
        VectorStats stats;
        stats.samples = values.size();
        if (values.empty()) {
            return stats;
        }
        const double count = static_cast<double>(values.size());

        for (const Eigen::Vector3d &value : values) {
            stats.mean += value;
        }
        stats.mean /= count;

        for (const Eigen::Vector3d &value : values) {
            stats.std_dev += (value - stats.mean).cwiseAbs2();
        }
        stats.std_dev = (stats.std_dev / count).cwiseSqrt();

        return stats;
    }
}
