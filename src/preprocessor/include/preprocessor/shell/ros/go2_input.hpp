#pragma once

#include "preprocessor/shell/ros/robot_input.hpp"

#include <cstdint>
#include <limits>

#include <rclcpp/subscription_base.hpp>

namespace preprocessor {
    /// The Unitree Go2: points from the L1 lidar on /utlidar/cloud, IMU from the body state on
    /// /sportmodestate. The lidar's own IMU (/utlidar/imu) is not used: its accelerometer is
    /// synthetic. Topic names are fixed; ROS remapping covers other names.
    class Go2Input : public RobotInput {
    public:
        void subscribe(rclcpp::Node &node, CloudCallback on_cloud, ImuCallback on_imu) override;

    private:
        // base type, so this header does not pull in the Unitree messages.
        rclcpp::SubscriptionBase::SharedPtr cloud_subscription_;
        rclcpp::SubscriptionBase::SharedPtr body_state_subscription_;
        std::int64_t last_imu_stamp_ns_ = std::numeric_limits<std::int64_t>::min();
    };
}
