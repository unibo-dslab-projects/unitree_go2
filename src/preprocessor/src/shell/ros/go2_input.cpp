#include "preprocessor/shell/ros/go2_input.hpp"
#include "preprocessor/shell/ros/messages.hpp"

#include <array>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <unitree_go/msg/sport_mode_state.hpp>

namespace preprocessor {
    namespace {

        constexpr char kCloudTopic[] = "/utlidar/cloud";
        constexpr char kBodyStateTopic[] = "/sportmodestate";
        constexpr int kLogPeriodMs = 2000;

        Eigen::Vector3f to_eigen(const std::array<float, 3> &values)
        {
            return Eigen::Vector3f(values[0], values[1], values[2]);
        }

    }  // namespace

    void Go2Input::subscribe(rclcpp::Node &node, CloudCallback on_cloud, ImuCallback on_imu)
    {
        cloud_subscription_ = node.create_subscription<sensor_msgs::msg::PointCloud2>(
            kCloudTopic, rclcpp::SensorDataQoS(),
            [&node, on_cloud = std::move(on_cloud)](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
                std::vector<Point> points;
                try {
                    points = from_message(*message);
                } catch (const std::runtime_error &error) {
                    RCLCPP_ERROR_THROTTLE(
                        node.get_logger(), *node.get_clock(), kLogPeriodMs, "cloud skipped: %s", error.what());
                    return;
                }
                on_cloud(std::move(points), message->header);
            });

        body_state_subscription_ = node.create_subscription<unitree_go::msg::SportModeState>(
            kBodyStateTopic, rclcpp::SensorDataQoS(),
            [this, on_imu = std::move(on_imu)](unitree_go::msg::SportModeState::ConstSharedPtr message) {
                // the stamp inside the message uses the lidar's clock; the receive time does not.
                const std::int64_t stamp_ns = rclcpp::Time(message->stamp.sec, message->stamp.nanosec).nanoseconds();
                // avoid duplicate messages
                if (stamp_ns <= last_imu_stamp_ns_) {
                    return;
                }
                last_imu_stamp_ns_ = stamp_ns;

                std_msgs::msg::Header header;
                header.stamp.sec = message->stamp.sec;
                header.stamp.nanosec = message->stamp.nanosec;
                on_imu(
                    ImuSample{to_eigen(message->imu_state.gyroscope), to_eigen(message->imu_state.accelerometer)},
                    header);
            });
    }
}
