// Unit tests for find_floor() and angle_between_directions_deg().
#include "calibration/floor.hpp"

#include <gtest/gtest.h>

#include <random>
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
