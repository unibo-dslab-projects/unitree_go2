#include "preprocessor/shell/ros/node.hpp"
#include "preprocessor/core/calibration.hpp"
#include "preprocessor/core/imu.hpp"
#include "preprocessor/core/preprocess.hpp"
#include "preprocessor/shell/ros/go2_input.hpp"
#include "preprocessor/shell/ros/messages.hpp"
#include "preprocessor/shell/ros/robot_input.hpp"

#include <cstddef>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <geometry_msgs/msg/vector3.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace preprocessor {
    namespace {

        constexpr char kCloudOutputTopic[] = "~/cloud";
        constexpr char kImuOutputTopic[] = "~/imu";
        constexpr char kBaseFrame[] = "base_link";
        constexpr int kCloudQueueSize = 10;
        constexpr int kImuQueueSize = 50;  // the IMU publishes much faster than the lidar
        constexpr int kLogPeriodMs = 2000;

        // the node reads its settings once at start-up, so a later `ros2 param set`
        // would be silently ignored. Read-only makes it fail with an error instead.
        rcl_interfaces::msg::ParameterDescriptor read_only()
        {
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            return descriptor;
        }

        /// Declares a parameter that has no default: the value must come from a parameter file.
        /// Throws std::invalid_argument naming the key when it is missing or has another type
        /// (an integer such as `0` where a double is expected counts as another type).
        template <typename T> T declare_required(rclcpp::Node &node, const std::string &name)
        {
            const rclcpp::ParameterValue value = node.declare_parameter(name, rclcpp::ParameterValue{}, read_only());
            if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
                throw std::invalid_argument(name + " is missing from the parameter files");
            }
            try {
                return value.get<T>();
            } catch (const rclcpp::ParameterTypeException &error) {
                throw std::invalid_argument(name + ": " + error.what());
            }
        }

        /// ROS parameters have no float type: declared as double, stored as float (required by PointCloud2).
        float declare_float(rclcpp::Node &node, const std::string &name)
        {
            return static_cast<float>(declare_required<double>(node, name));
        }

        // the conversion functions do not know the parameter, so its name is added here.
        Eigen::Matrix3f declare_rotation(rclcpp::Node &node, const std::string &name)
        {
            const auto values = declare_required<std::vector<double>>(node, name);
            try {
                return rotation_from_parameter(values);
            } catch (const std::invalid_argument &error) {
                throw std::invalid_argument(name + ": " + error.what());
            }
        }

        Eigen::Vector3f declare_vector3(rclcpp::Node &node, const std::string &name)
        {
            const auto values = declare_required<std::vector<double>>(node, name);
            try {
                return vector_from_parameter(values);
            } catch (const std::invalid_argument &error) {
                throw std::invalid_argument(name + ": " + error.what());
            }
        }

        // names as calibration writes them (report.cpp): a typo leaves the right key missing.
        SensorCalibration read_calibration(rclcpp::Node &node)
        {
            SensorCalibration calibration;

            calibration.lidar_to_base_link.linear() = declare_rotation(node, "lidar_to_base_link.rotation");
            calibration.lidar_to_base_link.translation() = declare_vector3(node, "lidar_to_base_link.translation");
            calibration.body_imu.gyro_bias.x() = declare_float(node, "body_imu.gyro_bias.x");
            calibration.body_imu.gyro_bias.y() = declare_float(node, "body_imu.gyro_bias.y");
            calibration.body_imu.gyro_bias.z() = declare_float(node, "body_imu.gyro_bias.z");
            calibration.body_imu.accel_scale = declare_float(node, "body_imu.accel_scale");

            calibration.range_offset = declare_float(node, "range_offset");

            return calibration;
        }

        // one line per value, so the log shows whether the parameter file was applied.
        std::string describe(const SensorCalibration &calibration)
        {
            const Eigen::IOFormat one_line(6, Eigen::DontAlignCols, ", ", "; ", "", "", "[", "]");
            std::ostringstream out;

            out << "lidar_to_base_link rotation " << calibration.lidar_to_base_link.linear().format(one_line)
                << ", translation " << calibration.lidar_to_base_link.translation().transpose().format(one_line)
                << " m\n"
                << "body_imu gyro_bias " << calibration.body_imu.gyro_bias.transpose().format(one_line)
                << " rad/s, accel_scale " << calibration.body_imu.accel_scale << '\n'
                << "range_offset " << calibration.range_offset << " m";

            return out.str();
        }

        geometry_msgs::msg::Vector3 to_vector_message(const Eigen::Vector3f &vector)
        {
            geometry_msgs::msg::Vector3 message;

            message.x = vector.x();
            message.y = vector.y();
            message.z = vector.z();

            return message;
        }

    }  // namespace

    PreprocessorNode::PreprocessorNode() : Node("preprocessor")
    {
        robot_input_ = get_robot_input_by_type(declare_required<std::string>(*this, "robot"));

        // where the lidar sees the robot's own back, base_link frame, metres.
        robot_body_.min_x = declare_float(*this, "robot_box.min_x");
        robot_body_.max_x = declare_float(*this, "robot_box.max_x");
        robot_body_.min_y = declare_float(*this, "robot_box.min_y");
        robot_body_.max_y = declare_float(*this, "robot_box.max_y");
        robot_body_.min_z = declare_float(*this, "robot_box.min_z");
        robot_body_.max_z = declare_float(*this, "robot_box.max_z");

        calibration_ = read_calibration(*this);
        RCLCPP_INFO(get_logger(), "calibration:\n%s", describe(calibration_).c_str());

        cloud_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(kCloudOutputTopic, kCloudQueueSize);
        imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(kImuOutputTopic, kImuQueueSize);

        robot_input_->subscribe(
            *this,
            [this](std::vector<Point> points, const std_msgs::msg::Header &header) {
                on_cloud(std::move(points), header);
            },
            [this](ImuSample sample, const std_msgs::msg::Header &header) { on_imu(sample, header); });
    }

    void PreprocessorNode::on_cloud(std::vector<Point> points, const std_msgs::msg::Header &input_header)
    {
        const std::size_t points_in = points.size();

        points = preprocess_cloud(
            std::move(points), calibration_.lidar_to_base_link, robot_body_, calibration_.range_offset);

        std_msgs::msg::Header header = input_header;
        header.frame_id = kBaseFrame;
        cloud_publisher_->publish(to_message(points, header));

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), kLogPeriodMs, "points in %zu, out %zu, robot points removed %zu", points_in,
            points.size(), points_in - points.size());
    }

    void PreprocessorNode::on_imu(ImuSample sample, const std_msgs::msg::Header &input_header)
    {
        // a new message, so the covariances stay all zero ("unknown"), and the orientation stays
        // the identity (w = 1): Point-LIO reads only the rates and the acceleration.
        sensor_msgs::msg::Imu body_imu;
        body_imu.header = input_header;
        body_imu.header.frame_id = kBaseFrame;
        const ImuSample corrected = correct(sample, calibration_.body_imu);
        body_imu.angular_velocity = to_vector_message(corrected.gyro);
        body_imu.linear_acceleration = to_vector_message(corrected.accel);

        imu_publisher_->publish(body_imu);
    }
}
