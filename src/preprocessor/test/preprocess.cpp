// Unit tests for lidar_to_base_link(), remove_robot_points() and preprocess_cloud().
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
// Body point (-0.4, 0.1, -0.25), in the middle of the robot box, taken back
// into the lidar frame. Outside the box if read in the lidar frame.
constexpr Point kRawRobotBack{0.4391F, 0.1F, 0.0920F, 2.0F, 0, 0.0F};
// Inside the box if read in the lidar frame, but at base_link (0.31, 0, 0.35),
// clear of the robot.
constexpr Point kRawBoxDecoy{-0.4F, 0.0F, -0.3F, 3.0F, 0, 0.0F};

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
        lidar_to_base_link({Point{-1.943F, 0.0F, 0.476F, 40.0F, 5, 0.01F}, kRawRobotBack}, cmu_lidar_to_base_link());

    ASSERT_EQ(points.size(), 2U);
    EXPECT_FLOAT_EQ(points[0].intensity, 40.0F);
    EXPECT_EQ(points[0].ring, 5U);
    EXPECT_FLOAT_EQ(points[0].time, 0.01F);
}

// From -1 to 1 on every axis, so it is easy to see which points fall inside.
constexpr Box kUnitBox{-1.0F, 1.0F, -1.0F, 1.0F, -1.0F, 1.0F};

TEST(RemoveRobotPoints, DropsOnlyPointsInsideAndKeepsTheOrder)
{
    const std::vector<Point> points{
        Point{2.0F, 0.0F, 0.0F, 1.0F, 0, 0.0F},   // outside
        Point{0.0F, 0.0F, 0.0F, 2.0F, 0, 0.0F},   // inside
        Point{0.0F, 0.0F, 5.0F, 3.0F, 0, 0.0F},   // outside
        Point{0.5F, -0.5F, 0.5F, 4.0F, 0, 0.0F},  // inside
        Point{-3.0F, 0.0F, 0.0F, 5.0F, 0, 0.0F},  // outside
    };

    const std::vector<Point> kept = remove_robot_points(points, kUnitBox);

    ASSERT_EQ(kept.size(), 3U);
    EXPECT_FLOAT_EQ(kept[0].intensity, 1.0F);
    EXPECT_FLOAT_EQ(kept[1].intensity, 3.0F);
    EXPECT_FLOAT_EQ(kept[2].intensity, 5.0F);
}

TEST(RemoveRobotPoints, EmptyInputGivesEmptyOutput)
{
    EXPECT_TRUE(remove_robot_points({}, kUnitBox).empty());
}

// CMU's robot box, the node's default. The raw points above were chosen for it.
constexpr Box kGo2RobotBody{-0.7F, -0.1F, -0.3F, 0.3F, -0.646825F, -0.046825F};
// the raw points above were chosen with exact ranges
constexpr float kNoRangeOffset = 0.0F;

// The robot box is defined in the base_link frame, so the filter must run after the
// turn. Swapping the order would keep the robot's back and drop the decoy.
TEST(PreprocessCloud, RemovesTheRobotsBackOnlyAfterTheTurn)
{
    const std::vector<Point> points = preprocess_cloud({kRawWallAhead, kRawRobotBack, kRawBoxDecoy},
                                                       cmu_lidar_to_base_link(), kGo2RobotBody, kNoRangeOffset);

    ASSERT_EQ(points.size(), 2U);
    EXPECT_FLOAT_EQ(points[0].intensity, 1.0F);  // wall
    EXPECT_FLOAT_EQ(points[1].intensity, 3.0F);  // decoy
}

TEST(PreprocessCloud, EmptyCloudStaysEmpty)
{
    EXPECT_TRUE(preprocess_cloud({}, cmu_lidar_to_base_link(), kGo2RobotBody, kNoRangeOffset).empty());
}

}  // namespace
}  // namespace preprocessor
