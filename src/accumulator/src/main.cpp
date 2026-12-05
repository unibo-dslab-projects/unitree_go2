#include "accumulator/shell/ros/node.hpp"

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        const auto node = std::make_shared<accumulator::AccumulatorNode>();
        rclcpp::spin(node);
        // spin returns on Ctrl-C; the map is still in memory here
        node->save_at_exit();
    } catch (const std::exception &error) {
        // a wrong parameter: one log line instead of an abort
        RCLCPP_FATAL(rclcpp::get_logger("accumulator"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}
