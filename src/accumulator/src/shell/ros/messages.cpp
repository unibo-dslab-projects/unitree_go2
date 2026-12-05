#include "accumulator/shell/ros/messages.hpp"

#include <cmath>
#include <cstdint>
#include <stdexcept>

#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace accumulator {
    namespace {
        bool is_finite(const Point &point)
        {
            return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
        }
    }  // namespace

    std::vector<Point> from_message(const sensor_msgs::msg::PointCloud2 &message)
    {
        std::vector<Point> points;
        const std::size_t point_count = static_cast<std::size_t>(message.width) * message.height;

        if (point_count == 0) {
            return points;
        }

        if (message.data.size() < point_count * message.point_step) {
            throw std::runtime_error("cloud data is shorter than width * height * point_step");
        }

        points.reserve(point_count);

        sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
        sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
        sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
        sensor_msgs::PointCloud2ConstIterator<float> intensity(message, "intensity");

        for (std::size_t i = 0; i < point_count; ++i) {
            const Point point{*x, *y, *z, *intensity};
            if (is_finite(point)) {
                points.push_back(point);
            }
            ++x;
            ++y;
            ++z;
            ++intensity;
        }

        return points;
    }

    sensor_msgs::msg::PointCloud2 to_message(const std::vector<Voxel> &voxels, const std_msgs::msg::Header &header)
    {
        using sensor_msgs::msg::PointField;

        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header = header;

        sensor_msgs::PointCloud2Modifier modifier(cloud);
        modifier.setPointCloud2Fields(
            5, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32, "intensity", 1,
            PointField::FLOAT32, "num_scan_seen", 1, PointField::UINT32);
        modifier.resize(voxels.size());
        cloud.is_dense = true;

        if (voxels.empty()) {
            return cloud;
        }

        sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
        sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
        sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
        sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
        sensor_msgs::PointCloud2Iterator<std::uint32_t> num_scan_seen(cloud, "num_scan_seen");

        for (const auto &voxel : voxels) {
            *x = voxel.mean.x;
            *y = voxel.mean.y;
            *z = voxel.mean.z;
            *intensity = voxel.mean.intensity;
            *num_scan_seen = voxel.num_scan_seen;
            ++x;
            ++y;
            ++z;
            ++intensity;
            ++num_scan_seen;
        }

        return cloud;
    }
}
