#include "accumulator/core/trajectory.hpp"

#include <iomanip>

namespace accumulator {
    namespace {
        constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
    }  // namespace

    void Trajectory::add(const Pose &pose)
    {
        if (poses_.empty() || pose.stamp_ns > poses_.back().stamp_ns) {
            poses_.push_back(pose);
        }
    }

    const std::vector<Pose> &Trajectory::poses() const
    {
        return poses_;
    }

    const Pose *Trajectory::find(std::int64_t stamp_ns) const
    {
        // the cloud asks right after its pose arrived: search from the newest
        for (auto pose = poses_.rbegin(); pose != poses_.rend(); ++pose) {
            if (pose->stamp_ns == stamp_ns) {
                return &*pose;
            }
            if (pose->stamp_ns < stamp_ns) {
                return nullptr;
            }
        }
        return nullptr;
    }

    void Trajectory::write_tum(std::ostream &out) const
    {
        out << std::fixed << std::setprecision(6);
        for (const auto &pose : poses_) {
            out << pose.stamp_ns / kNanosecondsPerSecond << "." << std::setw(9) << std::setfill('0')
                << pose.stamp_ns % kNanosecondsPerSecond << std::setfill(' ') << ' ' << pose.x << " " << pose.y << " "
                << pose.z << " " << pose.qx << " " << pose.qy << " " << pose.qz << " " << pose.qw << "\n";
        }
    }
}  // namespace accumulator
