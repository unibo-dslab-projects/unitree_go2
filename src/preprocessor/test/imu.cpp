// Unit tests for correct().
#include "preprocessor/core/imu.hpp"

#include <gtest/gtest.h>

#include <Eigen/Core>

namespace preprocessor {
namespace {

// Our Go2's body IMU at rest (2026-10-19 calibration bag), turning at 0.5 rad/s around z.
// Checks both parts at once, so a bias and a scale applied to the wrong reading fail.
TEST(Correct, SubtractsGyroBiasAndScalesEveryAccelAxis)
{
    const ImuSample still{Eigen::Vector3f(-0.0097F, 0.0108F, 0.4959F), Eigen::Vector3f(-0.146F, -0.133F, 9.444F)};
    const ImuCalibration calibration{Eigen::Vector3f(-0.0097F, 0.0108F, -0.0041F), 9.81F / still.accel.norm()};

    const ImuSample corrected = correct(still, calibration);

    EXPECT_NEAR(corrected.gyro.x(), 0.0F, 1e-6F);
    EXPECT_NEAR(corrected.gyro.y(), 0.0F, 1e-6F);
    EXPECT_NEAR(corrected.gyro.z(), 0.5F, 1e-6F);
    // |a| = 9.446 becomes Point-LIO's 9.81; the small sideways parts (stance tilt) grow too
    EXPECT_NEAR(corrected.accel.norm(), 9.81F, 1e-5F);
    EXPECT_NEAR(corrected.accel.x(), -0.15162F, 1e-5F);
    EXPECT_NEAR(corrected.accel.y(), -0.13813F, 1e-5F);
}

TEST(Correct, DefaultCalibrationKeepsTheReading)
{
    const ImuSample reading{Eigen::Vector3f(0.1F, -0.2F, 0.3F), Eigen::Vector3f(-0.146F, -0.133F, 9.444F)};

    const ImuSample corrected = correct(reading, ImuCalibration{});

    EXPECT_EQ(corrected.gyro, reading.gyro);
    EXPECT_EQ(corrected.accel, reading.accel);
}

}  // namespace
}  // namespace preprocessor
