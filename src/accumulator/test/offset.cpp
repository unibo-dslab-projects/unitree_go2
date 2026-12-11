// Unit tests for apply_offset() and lidar_center().
#include "accumulator/core/offset.hpp"

#include <gtest/gtest.h>

#include <cmath>

namespace accumulator {
    namespace {

        constexpr float kTolerance = 1e-5F;
        constexpr float kOffsetMetres = 0.128F;
        const Point kLidarInBaseLink{0.2822F, 0.0F, 0.0F};

        void expect_point_near(const Point &actual, const Point &expected)
        {
            EXPECT_NEAR(actual.x, expected.x, kTolerance);
            EXPECT_NEAR(actual.y, expected.y, kTolerance);
            EXPECT_NEAR(actual.z, expected.z, kTolerance);
        }

        TEST(ApplyOffset, ShortensTheRayFromTheOrigin)
        {
            const Point shortened = apply_offset(Point{}, Point{2.0F, 0.0F, 0.0F, 7.0F}, kOffsetMetres);

            expect_point_near(shortened, Point{2.0F - kOffsetMetres, 0.0F, 0.0F});
            EXPECT_FLOAT_EQ(shortened.intensity, 7.0F);
        }

        // the ray starts at the lidar, not at the map origin
        TEST(ApplyOffset, ShortensTheRayFromAMovedCentre)
        {
            const Point shortened = apply_offset(Point{1.0F, 1.0F, 0.0F}, Point{1.0F, 3.0F, 0.0F}, kOffsetMetres);

            expect_point_near(shortened, Point{1.0F, 3.0F - kOffsetMetres, 0.0F});
        }

        // a diagonal ray shrinks by the offset in total, not by the offset on each axis
        TEST(ApplyOffset, ShortensADiagonalRayAlongItself)
        {
            const Point shortened = apply_offset(Point{}, Point{1.0F, 1.0F, 0.0F}, kOffsetMetres);

            const float kept = 1.0F - kOffsetMetres / std::sqrt(2.0F);
            expect_point_near(shortened, Point{kept, kept, 0.0F});
        }

        TEST(ApplyOffset, LeavesAPointInsideTheOffsetAlone)
        {
            const Point inside{kOffsetMetres / 2.0F, 0.0F, 0.0F};

            expect_point_near(apply_offset(Point{}, inside, kOffsetMetres), inside);
        }

        TEST(LidarCenter, AddsTheMountToTheRobotPosition)
        {
            expect_point_near(
                lidar_center(Pose{0, 5.0, 0.0, 0.0}, kLidarInBaseLink), Point{5.0F + kLidarInBaseLink.x, 0.0F, 0.0F});
        }

        // robot turned 90 deg left: the lidar, ahead of the robot, now sits on +y
        TEST(LidarCenter, TurnsTheMountWithTheRobot)
        {
            const double half_sqrt2 = std::sqrt(0.5);

            expect_point_near(
                lidar_center(Pose{0, 0.0, 0.0, 0.0, 0.0, 0.0, half_sqrt2, half_sqrt2}, kLidarInBaseLink),
                Point{0.0F, kLidarInBaseLink.x, 0.0F});
        }

    }  // namespace
}  // namespace accumulator
