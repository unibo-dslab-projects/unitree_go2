#pragma once

#include "preprocessor/core/calibration.hpp"
#include "preprocessor/core/cloud.hpp"
#include "preprocessor/core/imu.hpp"
#include "preprocessor/core/preprocess.hpp"
#include "preprocessor/shell/ros/robot_input.hpp"

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>

namespace preprocessor {
    // takes a robot's lidar and IMU readings into the base frame for Point-LIO: the cloud
    // -> /preprocessor/cloud, the IMU calibrated -> /preprocessor/imu.
    // Where the readings come from is up to the RobotInput. Settings are read-only ROS parameters,
    // read once at start-up.
    class PreprocessorNode : public rclcpp::Node {
    public:
        PreprocessorNode();

    private:
        void on_cloud(std::vector<Point> points, const std_msgs::msg::Header &input_header);
        void on_imu(ImuSample sample, const std_msgs::msg::Header &input_header);

        SensorCalibration calibration_;
        FarFloor far_floor_;
        std::unique_ptr<RobotInput> robot_input_;

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    };
}
