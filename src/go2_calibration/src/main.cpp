#include "go2_calibration/bag_source.hpp"
#include "go2_calibration/buffer.hpp"
#include "go2_calibration/calibrate.hpp"
#include "go2_calibration/live_source.hpp"
#include "go2_calibration/messages.hpp"
#include "go2_calibration/report.hpp"

#include <cstddef>
#include <cstdint>
#include <ctime>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include <rclcpp/rclcpp.hpp>

namespace {
    struct Settings {
        std::string bag;  // empty: live run
        std::string output = "go2_calibration.yaml";
        std::string node_name = "go2_preprocessor";  // the node the parameter file is for
        std::size_t max_scans = 100;
        double still_s = 30.0;  // live only: gyroscope bias, lidar mount, floor
        go2_calibration::Topics topics;
        go2_calibration::Limits limits;
    };

    // Every setting is a ROS parameter (--ros-args -p name:=value, or --params-file); the defaults
    // are the ones in the structs.
    Settings read_settings(rclcpp::Node &node)
    {
        Settings s;
        s.bag = node.declare_parameter("bag", s.bag);
        s.output = node.declare_parameter("output", s.output);
        s.node_name = node.declare_parameter("node_name", s.node_name);
        s.max_scans =
            static_cast<std::size_t>(node.declare_parameter("max_scans", static_cast<std::int64_t>(s.max_scans)));

        s.topics.cloud = node.declare_parameter("topics.cloud", s.topics.cloud);
        s.topics.cloud_base = node.declare_parameter("topics.cloud_base", s.topics.cloud_base);
        s.topics.body_state = node.declare_parameter("topics.body_state", s.topics.body_state);
        s.topics.phase = node.declare_parameter("topics.phase", s.topics.phase);

        s.still_s = node.declare_parameter("still_s", s.still_s);
        // written so that NaN fails too; under 10 s the gyroscope bias is too noisy.
        if (!(s.still_s >= 10.0 && s.still_s <= 300.0)) {
            throw std::invalid_argument("still_s = " + std::to_string(s.still_s) + " is outside [10, 300]");
        }

        s.limits.min_matched_points = node.declare_parameter("limits.min_matched_points", s.limits.min_matched_points);
        s.limits.max_mount_error_mm = node.declare_parameter("limits.max_mount_error_mm", s.limits.max_mount_error_mm);
        s.limits.max_floor_tilt_deg = node.declare_parameter("limits.max_floor_tilt_deg", s.limits.max_floor_tilt_deg);
        s.limits.max_still_noise = node.declare_parameter("limits.max_still_noise", s.limits.max_still_noise);
        s.limits.max_accel_scale_error =
            node.declare_parameter("limits.max_accel_scale_error", s.limits.max_accel_scale_error);
        s.limits.max_body_tilt_deg = node.declare_parameter("limits.max_body_tilt_deg", s.limits.max_body_tilt_deg);
        return s;
    }

    std::string local_time_now()
    {
        const std::time_t now = std::time(nullptr);
        std::tm local{};
        localtime_r(&now, &local);
        std::ostringstream out;
        out << std::put_time(&local, "%F %T %Z");
        return out.str();
    }

    std::string describe(go2_calibration::LiveResult result)
    {
        switch (result) {
        case go2_calibration::LiveResult::completed:
            return "completed";
        case go2_calibration::LiveResult::no_data:
            return "a sensor topic is silent: is the robot on and ~/unitree_ros2/setup.sh sourced?";
        case go2_calibration::LiveResult::stopped:
            return "cancelled";
        }
        return "unknown";
    }

    int run()
    {
        // 1. settings.
        const auto node = std::make_shared<rclcpp::Node>("go2_calibration");
        const Settings settings = read_settings(*node);

        // 2. fill the buffer, from the robot or from a bag.
        go2_calibration::CalibrationBuffer buffer(settings.max_scans);
        std::string source = settings.bag;
        if (settings.bag.empty()) {
            std::cout << "the robot must stand still on a flat floor for " << settings.still_s << " s\n";
            const auto result = go2_calibration::run_live(*node, settings.topics, settings.still_s, buffer);
            if (result != go2_calibration::LiveResult::completed) {
                std::cerr << "error: live run: " << describe(result) << '\n';
                return 1;
            }
            source = "a live run";
        } else {
            std::cout << "reading " << settings.bag << "...\n";
            go2_calibration::read_bag(settings.bag, settings.topics, buffer);
        }

        // 3. calibrate and report.
        const go2_calibration::Calibration calibration = go2_calibration::calibrate(buffer.data(), settings.limits);
        std::cout << '\n';
        for (const std::string &line : go2_calibration::describe(calibration)) {
            std::cout << line << '\n';
        }

        // 4. write the file, only if every check passed.
        if (!calibration.passed()) {
            std::cerr << "\nerror: a check failed, " << settings.output << " not written\n";
            return 1;
        }
        std::ofstream file(settings.output);
        file << go2_calibration::to_parameter_file(calibration, settings.node_name, source, local_time_now());
        file.close();
        if (!file) {
            throw std::runtime_error("cannot write " + settings.output);
        }
        std::cout << "\nwritten: " << settings.output << '\n';
        return 0;
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    int exit_code = 1;
    try {
        exit_code = run();
    } catch (const std::exception &error) {
        std::cerr << "error: " << error.what() << '\n';
    }
    rclcpp::shutdown();
    return exit_code;
}
