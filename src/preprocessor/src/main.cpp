#include "preprocessor/preprocessor_node.hpp"

#include <memory>

#include <rclcpp/rclcpp.hpp>

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<preprocessor::PreprocessorNode>());
    rclcpp::shutdown();
    return 0;
}
