#pragma once

#include "accumulator/core/trajectory.hpp"
#include "accumulator/core/voxel_map.hpp"

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

#include <accumulator_msgs/msg/map_delta.hpp>
#include <accumulator_msgs/srv/get_map.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace accumulator {
    // collect Point-LIO's scans into a voxel map and its odometry into a trajectory
    // offering the map live as deltas, snapshots and on disk.
    class AccumulatorNode : public rclcpp::Node {
    public:
        AccumulatorNode();

        // saves the map; main calls it after spin returns on Ctrl-C,
        // so a run stopped by hand is never lost
        void save_at_exit();

    private:
        void on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &message);
        void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr &message);
        void publish_delta();
        void on_get_map(
            const std::shared_ptr<accumulator_msgs::srv::GetMap::Request> &request,
            std::shared_ptr<accumulator_msgs::srv::GetMap::Response> &response);
        void save_map();

        VoxelMap map_;
        Trajectory trajectory_;
        std::string output_dir_;

        std::uint32_t run_id_ = 0;
        std::uint64_t seq_ = 0;
        std::uint64_t scans_received_ = 0;
        std::string frame_id_;
        std::int64_t first_stamp_ns_ = 0;
        builtin_interfaces::msg::Time newest_stamp_;

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Publisher<accumulator_msgs::msg::MapDelta>::SharedPtr delta_pub_;
        rclcpp::Service<accumulator_msgs::srv::GetMap>::SharedPtr get_map_srv_;
        rclcpp::TimerBase::SharedPtr delta_timer_;
    };
}
