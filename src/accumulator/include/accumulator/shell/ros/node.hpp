#pragma once

#include "accumulator/core/trajectory.hpp"
#include "accumulator/core/voxel_map.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <accumulator_interfaces/msg/map_delta.hpp>
#include <accumulator_interfaces/srv/get_map.hpp>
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
        // shortens every ray from the lidar centre at `pose`, then adds the scan to the map
        void add_to_map(std::vector<Point> points, const Pose &pose);
        void publish_delta();
        void on_get_map(
            const std::shared_ptr<accumulator_interfaces::srv::GetMap::Request> &request,
            std::shared_ptr<accumulator_interfaces::srv::GetMap::Response> &response);
        void save_map();

        VoxelMap map_;
        Trajectory trajectory_;

        // a cloud whose pose has not arrived yet
        struct PendingCloud {
            std::int64_t stamp_ns = 0;
            std::vector<Point> points;
        };
        std::deque<PendingCloud> pending_clouds_;
        std::string output_dir_;
        double range_offset_metres_ = 0.0;
        Point lidar_in_base_link_;

        std::uint32_t run_id_ = 0;
        std::uint64_t seq_ = 0;
        std::string frame_id_;
        std::int64_t first_stamp_ns_ = 0;
        builtin_interfaces::msg::Time newest_stamp_;

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Publisher<accumulator_interfaces::msg::MapDelta>::SharedPtr delta_pub_;
        rclcpp::Service<accumulator_interfaces::srv::GetMap>::SharedPtr get_map_srv_;
        rclcpp::TimerBase::SharedPtr delta_timer_;
    };
}
