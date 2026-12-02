#include "preprocessor/shell/ros/robot_input.hpp"
#include "preprocessor/shell/ros/go2_input.hpp"

#include <memory>
#include <stdexcept>
#include <string>

namespace preprocessor {
    std::unique_ptr<RobotInput> get_robot_input_by_type(const std::string &type)
    {
        if (type == "go2") {
            return std::make_unique<Go2Input>();
        }
        throw std::invalid_argument("robot: unknown value \"" + type + "\", valid: go2");
    }
}
