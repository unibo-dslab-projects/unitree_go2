#pragma once

#include "go2_calibration/buffer.hpp"
#include "go2_calibration/messages.hpp"

#include <rclcpp/rclcpp.hpp>

namespace go2_calibration {
    // How a live run ended.
    enum class LiveResult {
        completed,  // still_s of samples recorded
        no_data,    // a topic sent nothing within 5 s of the start
        stopped,    // ROS shut down (Ctrl-C or SIGTERM)
    };

    // The live source: fills the buffer from the topics for still_s while the robot stands still,
    // publishing the current phase name on topics.phase at 50 Hz (so a bag recorded alongside can be
    // replayed by read_bag()). It first waits up to 5 s for every sensor topic. It sends the robot
    // nothing: whoever runs it makes the robot stand still.
    LiveResult run_live(rclcpp::Node &node, const Topics &topics, double still_s, CalibrationBuffer &buffer);
}
