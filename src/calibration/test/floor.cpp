// Unit tests for find_floor(), fit_range_offset() and angle_between_directions_deg().
#include "calibration/floor.hpp"

#include <gtest/gtest.h>

#include <random>
#include <stdexcept>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace calibration {
namespace {

constexpr double kAngleToleranceDeg = 1e-4;  // arc cosine of rounding, see test/fitting.cpp

Eigen::Matrix3d go2_lidar_to_base_link()
{
    return (Eigen::AngleAxisd(165.0 * EIGEN_PI / 180.0, Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(-123.0 * EIGEN_PI / 180.0, Eigen::Vector3d::UnitZ()))
        .toRotationMatrix();
}

// A room built in the base_link frame and seen from the tilted lidar (lidar = R^T * base_link): a 4 x 4 m
// floor 0.39 m below the lidar (41 x 41 points) and, if asked, a wall 1.5 m ahead.
std::vector<Eigen::Vector3d> room_in_lidar_frame(bool with_floor)
{
    const Eigen::Matrix3d base_link_to_lidar = go2_lidar_to_base_link().transpose();
    std::vector<Eigen::Vector3d> points;
    for (int i = -20; i <= 20; ++i) {
        for (int j = -20; j <= 20; ++j) {
            if (with_floor) {
                points.push_back(base_link_to_lidar * Eigen::Vector3d(0.1 * i, 0.1 * j, -0.39));
            }
        }
    }
    for (int j = -20; j <= 20; ++j) {
        for (int k = -3; k <= 10; ++k) {
            points.push_back(base_link_to_lidar * Eigen::Vector3d(1.5, 0.1 * j, 0.1 * k));
        }
    }
    return points;
}

TEST(FindFloor, FindsTheFloorUnderTheTiltedLidar)
{
    const auto floor = find_floor(room_in_lidar_frame(true));

    ASSERT_TRUE(floor.has_value());
    EXPECT_NEAR(floor->distance, 0.39, 1e-9);
    EXPECT_EQ(floor->inliers, std::size_t{41 * 41});
    // "Up" found in the lidar frame must be +z once turned into the base_link frame.
    EXPECT_LT(angle_between_directions_deg(go2_lidar_to_base_link() * floor->normal, Eigen::Vector3d::UnitZ()),
              kAngleToleranceDeg);
}

// The floor the L1 sees ahead, 0.5 to 4 m out, with the 26 mm noise of the real one. A different
// seed makes RANSAC start from a different plane; the floor found must not depend on it.
TEST(FindFloor, FindsTheSameFloorWhateverTheSeed)
{
    const Eigen::Matrix3d base_link_to_lidar = go2_lidar_to_base_link().transpose();
    std::mt19937 random(7);
    std::normal_distribution<double> noise_metres(0.0, 0.026);
    std::vector<Eigen::Vector3d> points;
    for (int i = 10; i <= 80; ++i) {
        for (int j = -30; j <= 30; ++j) {
            points.push_back(base_link_to_lidar * Eigen::Vector3d(0.05 * i, 0.05 * j, -0.39 + noise_metres(random)));
        }
    }

    for (unsigned int seed = 1; seed <= 5; ++seed) {
        FloorSearch search;
        search.seed = seed;
        const auto floor = find_floor(points, search);

        ASSERT_TRUE(floor.has_value());
        EXPECT_LT(angle_between_directions_deg(go2_lidar_to_base_link() * floor->normal, Eigen::Vector3d::UnitZ()), 0.1)
            << "seed " << seed;
    }
}

// The wall is the only plane, but 1.5 m away: too far to be the floor under the robot.
TEST(FindFloor, IgnoresPlanesOutsideTheDistanceRange)
{
    EXPECT_FALSE(find_floor(room_in_lidar_frame(false)).has_value());
}

TEST(FindFloor, NeedsThreePoints)
{
    EXPECT_FALSE(find_floor({Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX()}).has_value());
}

// The 4 x 4 m floor of room_in_lidar_frame() as a lidar sees it whose every range reads `offset`
// metres too long: each point slides along its own ray.
std::vector<Eigen::Vector3d> floor_with_range_offset(double offset)
{
    const Eigen::Matrix3d base_link_to_lidar = go2_lidar_to_base_link().transpose();
    std::vector<Eigen::Vector3d> points;
    for (int i = -20; i <= 20; ++i) {
        for (int j = -20; j <= 20; ++j) {
            const Eigen::Vector3d point = base_link_to_lidar * Eigen::Vector3d(0.1 * i, 0.1 * j, -0.39);
            points.push_back(point * (1.0 + offset / point.norm()));
        }
    }
    return points;
}

// The floor plane, "up" towards the lidar, somewhere inside the bowl the offset makes.
Plane floor_plane(double distance)
{
    Plane plane;
    plane.normal = go2_lidar_to_base_link().transpose() * Eigen::Vector3d::UnitZ();
    plane.distance = distance;
    return plane;
}

TEST(FitRangeOffset, RecoversTheOffsetAndTheTrueDistance)
{
    const RangeOffset range = fit_range_offset(floor_with_range_offset(0.12), floor_plane(0.45), 0.2);

    EXPECT_NEAR(range.offset, 0.12, 1e-9);
    EXPECT_NEAR(range.distance, 0.39, 1e-9);
    EXPECT_NEAR(range.residual, 0.0, 1e-9);
    EXPECT_EQ(range.points, std::size_t{41 * 41});
}

TEST(FitRangeOffset, ZeroForAnExactLidar)
{
    const RangeOffset range = fit_range_offset(floor_with_range_offset(0.0), floor_plane(0.39));

    EXPECT_NEAR(range.offset, 0.0, 1e-9);
    EXPECT_NEAR(range.distance, 0.39, 1e-9);
}

// The bowl spans 0.41 to 0.51 m; the wall of room_in_lidar_frame() comes no closer to the floor
// plane than 0.30 m from the lidar, outside the 0.35 to 0.55 m band, so it must not count.
TEST(FitRangeOffset, IgnoresPointsOutsideTheBand)
{
    std::vector<Eigen::Vector3d> points = floor_with_range_offset(0.12);
    const std::vector<Eigen::Vector3d> wall = room_in_lidar_frame(false);
    points.insert(points.end(), wall.begin(), wall.end());

    const RangeOffset range = fit_range_offset(points, floor_plane(0.45), 0.1);

    EXPECT_NEAR(range.offset, 0.12, 1e-9);
    EXPECT_EQ(range.points, std::size_t{41 * 41});
}

TEST(FitRangeOffset, NeedsPointsSeenAtDifferentAngles)
{
    const Eigen::Vector3d below = go2_lidar_to_base_link().transpose() * Eigen::Vector3d(0.0, 0.0, -0.39);

    EXPECT_THROW(fit_range_offset({below, below, below}, floor_plane(0.39)), std::invalid_argument);
    EXPECT_THROW(fit_range_offset({}, floor_plane(0.39)), std::invalid_argument);
}

TEST(AngleBetweenDirections, MeasuresTheAngleBetweenTwoDirections)
{
    const Eigen::Vector3d x = Eigen::Vector3d::UnitX();
    const Eigen::Vector3d z = Eigen::Vector3d::UnitZ();
    EXPECT_NEAR(angle_between_directions_deg(z, z), 0.0, kAngleToleranceDeg);
    EXPECT_NEAR(angle_between_directions_deg(x, z), 90.0, 1e-9);
    EXPECT_NEAR(angle_between_directions_deg(-z, z), 180.0, kAngleToleranceDeg);
    EXPECT_NEAR(angle_between_directions_deg(Eigen::Vector3d(0.0, 2.0, 2.0), z), 45.0, 1e-9);  // length does not matter
}

}  // namespace
}  // namespace calibration
