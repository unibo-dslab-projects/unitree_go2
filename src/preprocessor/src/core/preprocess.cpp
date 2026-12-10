#include "preprocessor/core/preprocess.hpp"

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace preprocessor {
    std::vector<Point> lidar_to_base_link(std::vector<Point> points, const Eigen::Isometry3f &transform)
    {
        for (auto &point : points) {
            const Eigen::Vector3f in_base_link = transform * Eigen::Vector3f(point.x, point.y, point.z);

            point.x = in_base_link.x();
            point.y = in_base_link.y();
            point.z = in_base_link.z();
        }

        return points;
    }
}
