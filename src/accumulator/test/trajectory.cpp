// Unit tests for Trajectory: order of the poses and the TUM text.
#include "accumulator/core/trajectory.hpp"

#include <gtest/gtest.h>

#include <sstream>

namespace accumulator {
    namespace {

        constexpr std::int64_t kOneSecondNs = 1'000'000'000;

        TEST(Trajectory, PoseNotNewerThanTheLastIsSkipped)
        {
            Trajectory trajectory;
            for (const std::int64_t stamp_ns : {1, 2, 2, 1, 3}) {
                trajectory.add(Pose{stamp_ns});
            }

            ASSERT_EQ(trajectory.poses().size(), 3U);
            EXPECT_EQ(trajectory.poses().back().stamp_ns, 3);
        }

        TEST(Trajectory, FindsOnlyTheExactStamp)
        {
            Trajectory trajectory;
            trajectory.add(Pose{10, 1.0});
            trajectory.add(Pose{20, 2.0});

            ASSERT_NE(trajectory.find(10), nullptr);
            EXPECT_EQ(trajectory.find(10)->x, 1.0);
            EXPECT_EQ(trajectory.find(15), nullptr);
            EXPECT_EQ(trajectory.find(30), nullptr);
        }

        // the nanoseconds keep their leading zeros: 1 s + 1 ns is not 1.1 s
        TEST(Trajectory, TumLineKeepsEveryNanosecond)
        {
            Trajectory trajectory;
            trajectory.add(Pose{kOneSecondNs + 1, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0});
            std::ostringstream tum;

            trajectory.write_tum(tum);

            EXPECT_EQ(tum.str(), "1.000000001 1.000000 2.000000 3.000000 0.000000 0.000000 0.000000 1.000000\n");
        }

    }  // namespace
}  // namespace accumulator
