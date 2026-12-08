#include "preprocessor/core/preprocess.hpp"

#include <cmath>
#include <cstddef>
#include <utility>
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

    std::vector<Point>
    drop_far_floor(std::vector<Point> points, const Eigen::Vector3f &lidar_position, const FarFloor &far_floor)
    {
        std::size_t kept_count = 0;

        for (const auto &point : points) {
            const float flat_distance = std::hypot(point.x - lidar_position.x(), point.y - lidar_position.y());
            const bool is_far_floor = point.z < far_floor.max_z && flat_distance > far_floor.distance;
            if (!is_far_floor) {
                points[kept_count++] = point;
            }
        }

        points.resize(kept_count);
        return points;
    }

    std::vector<Point> preprocess_cloud(
        std::vector<Point> points, const Eigen::Isometry3f &lidar_to_base_link_transform, float range_offset,
        const FarFloor &far_floor)
    {
        auto in_base_link =
            lidar_to_base_link(shorten_ranges(std::move(points), range_offset), lidar_to_base_link_transform);
        return drop_far_floor(std::move(in_base_link), lidar_to_base_link_transform.translation(), far_floor);
    }
}
