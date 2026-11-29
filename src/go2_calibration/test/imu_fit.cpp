// Unit tests for mean_and_std().
#include "go2_calibration/imu_fit.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>

namespace go2_calibration {
namespace {

TEST(MeanAndStd, AveragesEveryAxis)
{
    const VectorStats stats = mean_and_std({{1.0, 2.0, 3.0}, {3.0, 2.0, 1.0}});

    EXPECT_EQ(stats.samples, 2U);
    EXPECT_TRUE(stats.mean.isApprox(Eigen::Vector3d(2.0, 2.0, 2.0)));
    EXPECT_TRUE(stats.std_dev.isApprox(Eigen::Vector3d(1.0, 0.0, 1.0)));
}

TEST(MeanAndStd, EmptyGivesZeros)
{
    const VectorStats stats = mean_and_std({});

    EXPECT_EQ(stats.samples, 0U);
    EXPECT_TRUE(stats.mean.isZero());
}

}  // namespace
}  // namespace go2_calibration
