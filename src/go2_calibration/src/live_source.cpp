#include "go2_calibration/live_source.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>

namespace go2_calibration {
    namespace {
        constexpr double kPhaseRateHz = 50.0;
        constexpr double kWaitForTopicsS = 5.0;
        // room for the body state (about 300 Hz) while a cloud is converted.
        constexpr std::size_t kQueueSize = 100;
    }  // namespace

    LiveResult run_live(rclcpp::Node &node, const Topics &topics, double still_s, CalibrationBuffer &buffer)
    {
        // steady time, which must not stretch if the system clock is set.
        rclcpp::Clock steady(RCL_STEADY_TIME);
        const auto seconds_since = [&steady](const rclcpp::Time &time) { return (steady.now() - time).seconds(); };
        std::map<std::string, rclcpp::Time> last_seen;  // sensor topic -> steady time of its last message

        // 1. subscriptions fill the buffer; a publisher names the phase.
        const auto qos = rclcpp::SensorDataQoS().keep_last(kQueueSize);
        const auto body_subscription = node.create_subscription<unitree_go::msg::SportModeState>(
            topics.body_state, qos, [&](unitree_go::msg::SportModeState::ConstSharedPtr message) {
                last_seen[topics.body_state] = steady.now();
                buffer.add_body_imu(body_gyro(*message), body_accel(*message));
            });
        const auto on_cloud = [&](const std::string &topic, bool body_frame) {
            return [&, topic, body_frame](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
                last_seen[topic] = steady.now();
                if (buffer.wants_scans()) {  // converting a cloud is the slow part
                    buffer.add_scan(to_nanoseconds(message->header.stamp), to_scan_points(*message), body_frame);
                }
            };
        };
        const auto cloud_subscription =
            node.create_subscription<sensor_msgs::msg::PointCloud2>(topics.cloud, qos, on_cloud(topics.cloud, false));
        const auto cloud_base_subscription = node.create_subscription<sensor_msgs::msg::PointCloud2>(
            topics.cloud_base, qos, on_cloud(topics.cloud_base, true));
        const auto phase_publisher = node.create_publisher<std_msgs::msg::String>(topics.phase, 10);

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node.get_node_base_interface());
        const auto set_phase = [&](const std::string &name) {
            std_msgs::msg::String message;
            message.data = name;
            phase_publisher->publish(message);
            buffer.set_phase(name);
        };
        // spin_some() takes one message per subscription: at 50 Hz it kept 1 body sample in 5.
        // spin_once() runs every callback as soon as it is ready.
        const auto run_phase = [&](const std::string &name, const auto &is_over) {
            rclcpp::Time last_published = steady.now();
            set_phase(name);
            while (!is_over()) {
                if (!rclcpp::ok()) {
                    return false;
                }
                if (seconds_since(last_published) >= 1.0 / kPhaseRateHz) {
                    last_published = steady.now();
                    set_phase(name);
                }
                executor.spin_once(std::chrono::milliseconds(1));
            }
            return true;
        };

        // 2. every sensor topic must be alive before the still phase.
        const rclcpp::Time created = steady.now();
        const std::vector<std::string> sensor_topics{topics.cloud, topics.cloud_base, topics.body_state};
        const auto is_alive = [&](const std::string &topic) { return last_seen.count(topic) > 0; };
        const auto all_alive = [&]() { return std::all_of(sensor_topics.begin(), sensor_topics.end(), is_alive); };
        if (!run_phase("waiting", [&]() { return all_alive() || seconds_since(created) > kWaitForTopicsS; })) {
            return LiveResult::stopped;
        }
        for (const std::string &topic : sensor_topics) {
            if (!is_alive(topic)) {
                RCLCPP_ERROR(node.get_logger(), "no message on %s within %.0f s", topic.c_str(), kWaitForTopicsS);
                return LiveResult::no_data;
            }
        }

        // 3. the still phase.
        RCLCPP_INFO(node.get_logger(), "all topics alive, recording %.0f s still", still_s);
        const rclcpp::Time started = steady.now();
        if (!run_phase("still", [&]() { return seconds_since(started) >= still_s; })) {
            return LiveResult::stopped;
        }
        // a bag recorded alongside must not count what comes after as still.
        set_phase("stopping");
        return LiveResult::completed;
    }
}
