// Unit tests for lidar_to_base_link(), drop_far_floor() and preprocess_cloud().
#include "preprocessor/core/preprocess.hpp"

#include <gtest/gtest.h>

#include <vector>

#include <Eigen/Geometry>

namespace preprocessor {
namespace {
constexpr float kTolerance = 1e-3F;

// CMU's lidar mount, the node's default: 164.9 deg around the lidar's y axis
// (upside down plus 15.1 deg tilt), then 4.68 cm down. The raw points below
// were chosen for it.
Eigen::Isometry3f cmu_lidar_to_base_link()
{
    Eigen::Isometry3f transform = Eigen::Isometry3f::Identity();
    transform.linear() = Eigen::AngleAxisf(2.87820258F, Eigen::Vector3f::UnitY()).toRotationMatrix();
    transform.translation() = Eigen::Vector3f(0.0F, 0.0F, -0.046825F);
    return transform;
}
// A wall 2 m straight ahead of the robot.
constexpr Point kRawWallAhead{-1.943F, 0.0F, 0.476F, 1.0F, 0, 0.0F};

TEST(LidarToBaseLink, WallStraightAheadEndsUpTwoMetresAhead)
{
    const std::vector<Point> raw{kRawWallAhead};

    const std::vector<Point> points = lidar_to_base_link(raw, cmu_lidar_to_base_link());

    ASSERT_EQ(points.size(), 1U);
    EXPECT_NEAR(points[0].x, 2.0F, kTolerance);
    EXPECT_NEAR(points[0].y, 0.0F, kTolerance);
    EXPECT_NEAR(points[0].z, 0.0F, kTolerance);
    EXPECT_FLOAT_EQ(raw[0].x, kRawWallAhead.x);  // the caller's copy is left alone
}

// The base_link origin sits 4.68 cm above the lidar centre (CMU convention), so the
// lidar centre ends up just below it. A shift with the wrong sign puts it above.
TEST(LidarToBaseLink, LidarCentreEndsUpBelowTheBodyOrigin)
{
    const std::vector<Point> points =
        lidar_to_base_link({Point{0.0F, 0.0F, 0.0F, 0.0F, 0, 0.0F}}, cmu_lidar_to_base_link());

    ASSERT_EQ(points.size(), 1U);
    EXPECT_FLOAT_EQ(points[0].x, 0.0F);
    EXPECT_FLOAT_EQ(points[0].y, 0.0F);
    EXPECT_FLOAT_EQ(points[0].z, -0.046825F);
}

// Changing frame must not drop points (filtering is a separate step), nor touch
// the per-point fields Point-LIO reads.
TEST(LidarToBaseLink, KeepsEveryPointAndItsOtherFields)
{
    const std::vector<Point> points =
        lidar_to_base_link({Point{-1.943F, 0.0F, 0.476F, 40.0F, 5, 0.01F}, kRawWallAhead}, cmu_lidar_to_base_link());

    ASSERT_EQ(points.size(), 2U);
    EXPECT_FLOAT_EQ(points[0].intensity, 40.0F);
    EXPECT_EQ(points[0].ring, 5U);
    EXPECT_FLOAT_EQ(points[0].time, 0.01F);
}

// the lidar sits 0.2 m ahead of base_link; floor 0.3 m below it.
const Eigen::Vector3f kLidarAhead(0.2F, 0.0F, 0.0F);
constexpr FarFloor kFarFloor{1.5F, -0.15F};
constexpr float kFloorZ = -0.3F;

TEST(DropFarFloor, DropsFloorBeyondTheDistance)
{
    const std::vector<Point> points =
        drop_far_floor({Point{3.0F, 0.0F, kFloorZ, 0.0F, 0, 0.0F}}, kLidarAhead, kFarFloor);

    EXPECT_TRUE(points.empty());
}

// 1.6 m from base_link but 1.4 m from the lidar: the distance is the lidar's.
TEST(DropFarFloor, KeepsFloorWithinTheDistanceOfTheLidar)
{
    const std::vector<Point> points =
        drop_far_floor({Point{1.6F, 0.0F, kFloorZ, 0.0F, 0, 0.0F}}, kLidarAhead, kFarFloor);

    EXPECT_EQ(points.size(), 1U);
}

TEST(DropFarFloor, KeepsAFarWall)
{
    const std::vector<Point> points = drop_far_floor({Point{3.0F, 0.0F, 0.5F, 0.0F, 0, 0.0F}}, kLidarAhead, kFarFloor);

    EXPECT_EQ(points.size(), 1U);
}

// the raw points above were chosen with exact ranges
constexpr float kNoRangeOffset = 0.0F;

TEST(PreprocessCloud, EmptyCloudStaysEmpty)
{
    EXPECT_TRUE(preprocess_cloud({}, cmu_lidar_to_base_link(), kNoRangeOffset, kFarFloor).empty());
}

}  // namespace
}  // namespace preprocessor
