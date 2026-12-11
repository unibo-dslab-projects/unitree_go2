#include "accumulator/shell/ros/node.hpp"
#include "accumulator/core/offset.hpp"
#include "accumulator/shell/io/map_io.hpp"
#include "accumulator/shell/ros/messages.hpp"

#include <cinttypes>
#include <cstdint>
#include <filesystem>
#include <random>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>

namespace accumulator {
    namespace {
        constexpr int kInputQueueSize = 100;
        constexpr int kDeltaQueueSize = 25;
        constexpr int kLogPeriodMs = 2'000;
        constexpr std::size_t kMaxPendingClouds = 10;

        rcl_interfaces::msg::ParameterDescriptor read_only()
        {
            rcl_interfaces::msg::ParameterDescriptor descriptor;
            descriptor.read_only = true;
            return descriptor;
        }

        /// Declares a parameter that has no default: the value must come from a parameter file.
        /// Throws std::invalid_argument naming the key when it is missing or has another type
        /// (an integer such as `2` where a double is expected counts as another type).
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

        double declare_rate(rclcpp::Node &node, const std::string &name)
        {
            const double rate = declare_required<double>(node, name);
            if (rate <= 0.0) {
                throw std::invalid_argument(name + " must be positive");
            }
            return rate;
        }

        // checked at start-up: an empty folder would lose the map only at Ctrl-C
        std::string declare_output_dir(rclcpp::Node &node)
        {
            std::string output_dir = declare_required<std::string>(node, "output_dir");
            if (output_dir.empty()) {
                throw std::invalid_argument("output_dir must not be empty");
            }
            return output_dir;
        }

        double declare_range_offset(rclcpp::Node &node)
        {
            const double range_offset_metres = declare_required<double>(node, "range_offset");
            if (range_offset_metres < 0.0) {
                throw std::invalid_argument("range_offset must not be negative");
            }
            return range_offset_metres;
        }

        Point declare_lidar_in_base_link(rclcpp::Node &node)
        {
            const auto xyz = declare_required<std::vector<double>>(node, "lidar_in_base_link");
            if (xyz.size() != 3) {
                throw std::invalid_argument("lidar_in_base_link must have 3 values: x, y, z");
            }
            return {static_cast<float>(xyz[0]), static_cast<float>(xyz[1]), static_cast<float>(xyz[2])};
        }

        std::chrono::nanoseconds period_of(double rate_hz)
        {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::seconds(1) / rate_hz);
        }

        std::int64_t to_nanoseconds(const builtin_interfaces::msg::Time &stamp)
        {
            return rclcpp::Time(stamp).nanoseconds();
        }
    }  // namespace

    AccumulatorNode::AccumulatorNode()
        : Node("accumulator"), map_(declare_required<double>(*this, "voxel_size"))  // no default constructor
    {
        const double delta_rate_hz = declare_rate(*this, "delta_rate_hz");
        output_dir_ = declare_output_dir(*this);
        range_offset_metres_ = declare_range_offset(*this);
        lidar_in_base_link_ = declare_lidar_in_base_link(*this);

        run_id_ = std::random_device{}();

        const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(kInputQueueSize)).reliable();

        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            "cloud", input_qos, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) { on_cloud(message); });
        odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "odom", input_qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr message) { on_odometry(message); });
        delta_pub_ = create_publisher<accumulator_interfaces::msg::MapDelta>(
            "~/delta", rclcpp::QoS(rclcpp::KeepLast(kDeltaQueueSize)).reliable());
        get_map_srv_ = create_service<accumulator_interfaces::srv::GetMap>(
            "~/get_map", [this](
                             const std::shared_ptr<accumulator_interfaces::srv::GetMap::Request> request,
                             std::shared_ptr<accumulator_interfaces::srv::GetMap::Response> response) {
                on_get_map(request, response);
            });
        delta_timer_ = create_wall_timer(period_of(delta_rate_hz), [this]() { publish_delta(); });

        RCLCPP_INFO(
            get_logger(), "voxel size %.3f m, delta %.1f Hz, range offset %.3f m, run_id %u, output_dir %s",
            map_.voxel_size(), delta_rate_hz, range_offset_metres_, run_id_, output_dir_.c_str());
    }

    void AccumulatorNode::on_cloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &message)
    {
        std::vector<Point> points;

        try {
            points = from_message(*message);
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_logger(), "Failed to convert cloud: %s", e.what());
            return;
        }

        // the first scan fixes the map frame and the name of the save folder
        if (frame_id_.empty()) {
            frame_id_ = message->header.frame_id;
            first_stamp_ns_ = to_nanoseconds(message->header.stamp);
            RCLCPP_INFO(
                get_logger(), "First scan: frame_id=%s, stamp=%" PRId64 " ns", frame_id_.c_str(), first_stamp_ns_);
        } else if (message->header.frame_id != frame_id_) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), kLogPeriodMs, "Frame ID mismatch: expected %s, got %s", frame_id_.c_str(),
                message->header.frame_id.c_str());
            return;
        }

        newest_stamp_ = message->header.stamp;
        const std::int64_t stamp_ns = to_nanoseconds(message->header.stamp);
        if (const Pose *pose = trajectory_.find(stamp_ns)) {
            add_to_map(std::move(points), *pose);
            return;
        }

        pending_clouds_.push_back(PendingCloud{stamp_ns, std::move(points)});
        if (pending_clouds_.size() > kMaxPendingClouds) {
            pending_clouds_.pop_front();
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogPeriodMs, "cloud dropped: no pose with its stamp");
        }
    }

    void AccumulatorNode::add_to_map(std::vector<Point> points, const Pose &pose)
    {
        const Point center = lidar_center(pose, lidar_in_base_link_);
        for (Point &point : points) {
            point = apply_offset(center, point, static_cast<float>(range_offset_metres_));
        }
        const std::size_t added = map_.add_scan(points);

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), kLogPeriodMs, "Voxels %zu, added %zu points from cloud", map_.size(), added);
    }

    void AccumulatorNode::on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr &message)
    {
        const auto &position = message->pose.pose.position;
        const auto &orientation = message->pose.pose.orientation;

        trajectory_.add(
            Pose{
                to_nanoseconds(message->header.stamp),
                position.x,
                position.y,
                position.z,
                orientation.x,
                orientation.y,
                orientation.z,
                orientation.w,
            });

        // clouds stamped up to this pose either match one now or never will
        const std::int64_t stamp_ns = to_nanoseconds(message->header.stamp);
        while (!pending_clouds_.empty() && pending_clouds_.front().stamp_ns <= stamp_ns) {
            PendingCloud cloud = std::move(pending_clouds_.front());
            pending_clouds_.pop_front();
            if (const Pose *pose = trajectory_.find(cloud.stamp_ns)) {
                add_to_map(std::move(cloud.points), *pose);
            } else {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogPeriodMs, "cloud dropped: no pose with its stamp");
            }
        }
    }

    void AccumulatorNode::publish_delta()
    {
        const std::vector<Voxel> voxels = map_.take_changed_voxels();
        if (voxels.empty()) {
            return;
        }
        std_msgs::msg::Header header;
        header.stamp = newest_stamp_;
        header.frame_id = frame_id_;

        accumulator_interfaces::msg::MapDelta delta;
        delta.header = header;
        delta.run_id = run_id_;
        delta.seq = ++seq_;
        delta.points = to_message(voxels, header);
        delta_pub_->publish(delta);
    }

    void AccumulatorNode::on_get_map(
        const std::shared_ptr<accumulator_interfaces::srv::GetMap::Request> & /*request*/,
        std::shared_ptr<accumulator_interfaces::srv::GetMap::Response> &response)
    {
        // sending pending points as a delta, so the snapshot matches seq_ exactly
        publish_delta();

        std_msgs::msg::Header header;
        header.stamp = newest_stamp_;
        header.frame_id = frame_id_;
        response->run_id = run_id_;
        response->seq = seq_;
        response->voxel_size = map_.voxel_size();
        response->points = to_message(map_.all(), header);
    }

    void AccumulatorNode::save_at_exit()
    {
        // stopped before the first scan: nothing to keep, not a fault
        if (!map_.size()) {
            RCLCPP_WARN(get_logger(), "map is empty, nothing saved");
            return;
        }

        try {
            save_map();
        } catch (const std::exception &e) {
            RCLCPP_ERROR(get_logger(), "save at exit failed: %s", e.what());
        }
    }

    void AccumulatorNode::save_map()
    {
        const std::filesystem::path folder = make_run_folder(output_dir_, first_stamp_ns_);
        save_pcd(folder / "map.pcd", map_.all());
        save_tum(folder / "trajectory.tum", trajectory_);
        RCLCPP_INFO(
            get_logger(), "saved %zu points and %zu poses to %s", map_.size(), trajectory_.poses().size(),
            folder.string().c_str());
    }
}
