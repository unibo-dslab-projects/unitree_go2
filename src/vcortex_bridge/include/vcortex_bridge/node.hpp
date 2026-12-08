#pragma once

#include "vcortex_bridge/ingest_client.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <accumulator_interfaces/msg/map_delta.hpp>
#include <accumulator_interfaces/srv/get_map.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace vcortex_bridge {
    // one robot pose, as the backend stores it
    struct Pose {
        std::int64_t time_ns;
        float x, y, z, yaw;
    };

    // carries accumulator's map and Point-LIO's poses to the vcortex backend.
    // every new session starts with a full map from GetMap, then the deltas that follow it.
    class BridgeNode : public rclcpp::Node {
    public:
        BridgeNode();

    private:
        void request_map_if_needed();
        void on_map(std::uint64_t session, const accumulator_interfaces::srv::GetMap::Response &map);
        void on_delta(const accumulator_interfaces::msg::MapDelta::ConstSharedPtr &delta);
        void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr &odometry);
        void send_poses();
        bool synced() const;

        std::string backend_host_;
        std::string backend_port_;
        std::string token_;

        // made once the first map names its frame: the hello needs it and the voxel size
        std::unique_ptr<IngestClient> client_;
        // session that has the map; deltas and poses go only to it
        std::uint64_t synced_session_ = 0;
        std::uint32_t run_id_ = 0;
        std::uint64_t seq_ = 0;  // last delta the backend has
        std::optional<std::chrono::steady_clock::time_point> map_requested_;
        // a delta can overtake the map answer it follows: keep it until the map is sent
        std::vector<accumulator_interfaces::msg::MapDelta::ConstSharedPtr> deltas_while_waiting_;
        std::vector<Pose> poses_;

        rclcpp::Subscription<accumulator_interfaces::msg::MapDelta>::SharedPtr delta_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
        rclcpp::Client<accumulator_interfaces::srv::GetMap>::SharedPtr get_map_;
        rclcpp::TimerBase::SharedPtr map_timer_;
        rclcpp::TimerBase::SharedPtr pose_timer_;
    };
}
