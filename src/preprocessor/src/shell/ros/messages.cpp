#include "preprocessor/shell/ros/messages.hpp"
#include "preprocessor/core/cloud.hpp"

#include <cmath>
#include <sensor_msgs/msg/detail/point_cloud2__struct.hpp>
#include <sensor_msgs/msg/detail/point_field__struct.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace preprocessor {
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
            throw std::runtime_error("cloud data is shorter than width x height x point_step");
        }

        // init ROS iterators to safely read individual point fields from raw binary data
        sensor_msgs::PointCloud2ConstIterator<float> x(message, "x");
        sensor_msgs::PointCloud2ConstIterator<float> y(message, "y");
        sensor_msgs::PointCloud2ConstIterator<float> z(message, "z");
        sensor_msgs::PointCloud2ConstIterator<float> intensity(message, "intensity");
        sensor_msgs::PointCloud2ConstIterator<std::uint16_t> ring(message, "ring");
        sensor_msgs::PointCloud2ConstIterator<float> time(message, "time");

        // reserve memory to avoid repeated allocations
        points.reserve(point_count);

        // iterate through all points, extract field values, and advance iterators
        for (std::size_t i = 0; i < point_count; ++i) {
            points.push_back(Point{*x, *y, *z, *intensity, *ring, *time});

            ++x;
            ++y;
            ++z;
            ++intensity;
            ++ring;
            ++time;
        }

        return points;
    }

    sensor_msgs::msg::PointCloud2 to_message(const std::vector<Point> &points, const std_msgs::msg::Header &header)
    {
        using sensor_msgs::msg::PointField;

        sensor_msgs::msg::PointCloud2 message;
        message.header = header;

        sensor_msgs::PointCloud2Modifier modifier(message);
        modifier.setPointCloud2Fields(
            6, "x", 1, PointField::FLOAT32, "y", 1, PointField::FLOAT32, "z", 1, PointField::FLOAT32, "intensity", 1,
            PointField::FLOAT32, "ring", 1, PointField::UINT16, "time", 1, PointField::FLOAT32);
        modifier.resize(points.size());
        message.is_dense = true;  // Assumed dense initially; set to false if NaN/Inf found

        if (points.empty()) {
            return message;
        }

        // initialize ROS iterators to write points into the raw binary data buffer
        sensor_msgs::PointCloud2Iterator<float> x(message, "x");
        sensor_msgs::PointCloud2Iterator<float> y(message, "y");
        sensor_msgs::PointCloud2Iterator<float> z(message, "z");
        sensor_msgs::PointCloud2Iterator<float> intensity(message, "intensity");
        sensor_msgs::PointCloud2Iterator<std::uint16_t> ring(message, "ring");
        sensor_msgs::PointCloud2Iterator<float> time(message, "time");

        for (const auto &point : points) {
            *x = point.x;
            *y = point.y;
            *z = point.z;
            *intensity = point.intensity;
            *ring = point.ring;
            *time = point.time;

            // mark cloud as non-dense if any coordinate contains NaN or Inf
            if (!is_finite(point)) {
                message.is_dense = false;
            }

            ++x;
            ++y;
            ++z;
            ++intensity;
            ++ring;
            ++time;
        }

        return message;
    }
}
