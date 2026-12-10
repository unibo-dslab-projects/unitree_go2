#pragma once

#include <cstdint>
#include <ostream>
#include <vector>

namespace accumulator {
    struct Pose {
        std::int64_t stamp_ns = 0;
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double qx = 0.0;
        double qy = 0.0;
        double qz = 0.0;
        double qw = 1.0;
    };

    class Trajectory {
    public:
        void add(const Pose &pose);
        const std::vector<Pose> &poses() const;
        // the pose with exactly this stamp, or nullptr; Point-LIO stamps a cloud and its pose alike
        const Pose *find(std::int64_t stamp_ns) const;
        void write_tum(std::ostream &out) const;

    private:
        std::vector<Pose> poses_;
    };
}  // namespace accumulator
