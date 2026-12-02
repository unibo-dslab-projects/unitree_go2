#include "preprocessor/shell/ros/node.hpp"

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    int exit_code = 0;
    try {
        rclcpp::spin(std::make_shared<preprocessor::PreprocessorNode>());
    } catch (const std::exception &error) {
        // a missing or wrong parameter: one log line instead of an abort.
        RCLCPP_FATAL(rclcpp::get_logger("preprocessor"), "%s", error.what());
        exit_code = 1;
    }
    rclcpp::shutdown();
    return exit_code;
}
