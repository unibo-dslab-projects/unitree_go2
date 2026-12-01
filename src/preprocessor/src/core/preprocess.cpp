#include "preprocessor/core/preprocess.hpp"

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace preprocessor {
    std::vector<Point> lidar_to_body(std::vector<Point> points, const Eigen::Isometry3f &transform)
    {
        for (auto &point : points) {
            const Eigen::Vector3f body = transform * Eigen::Vector3f(point.x, point.y, point.z);

            point.x = body.x();
            point.y = body.y();
            point.z = body.z();
        }

        return points;
    }

    std::vector<Point> shorten_ranges(std::vector<Point> points, float offset)
    {
        if (offset == 0.0F) {
            return points;
        }

        std::size_t kept_count = 0;

        for (auto point : points) {
            const float range = Eigen::Vector3f(point.x, point.y, point.z).norm();
            if (range <= offset) {
                continue;
            }

            const float scale = (range - offset) / range;
            point.x *= scale;
            point.y *= scale;
            point.z *= scale;
            points[kept_count++] = point;
        }

        points.resize(kept_count);
        return points;
    }

    std::vector<Point> remove_robot_points(std::vector<Point> points, const Box &box)
    {
        const auto inside = [&box](const Point &point) { return box.contains(point); };
        points.erase(std::remove_if(points.begin(), points.end(), inside), points.end());
        return points;
    }

    std::vector<Point> preprocess_cloud(
        std::vector<Point> points, const Eigen::Isometry3f &lidar_to_body_transform, const Box &robot_body,
        float range_offset)
    {
        return remove_robot_points(
            lidar_to_body(shorten_ranges(std::move(points), range_offset), lidar_to_body_transform), robot_body);
    }
}
