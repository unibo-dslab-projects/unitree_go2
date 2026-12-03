#pragma once

#include "preprocessor/core/cloud.hpp"
#include "preprocessor/core/imu.hpp"

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/node.hpp>
#include <std_msgs/msg/header.hpp>

namespace preprocessor {
    /// Where one kind of robot's lidar and IMU readings come from. A subclass knows the robot's
    /// topics and message types and hands every reading over in the core types, so the node is the
    /// same for every robot.
    class RobotInput {
    public:
        /// The points of one cloud, in the lidar frame, with the header of the input message.
        using CloudCallback = std::function<void(std::vector<Point>, const std_msgs::msg::Header &)>;
        /// One IMU reading, with a header holding its stamp.
        using ImuCallback = std::function<void(ImuSample, const std_msgs::msg::Header &)>;

        virtual ~RobotInput() = default;

        /// Subscribes `node` to the robot's topics. The subscriptions live as long as this object,
        /// so the caller keeps it alive as long as the node.
        virtual void subscribe(rclcpp::Node &node, CloudCallback on_cloud, ImuCallback on_imu) = 0;
    };

    /// The input for the robot named `type` (the `robot` parameter). Throws std::invalid_argument
    /// listing the valid names for any other value.
    std::unique_ptr<RobotInput> get_robot_input_by_type(const std::string &type);
}
