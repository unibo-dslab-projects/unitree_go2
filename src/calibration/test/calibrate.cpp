// Unit tests for calibrate(): a synthetic Go2 whose every frame is known must come back, and data
// that is wrong or missing must fail a check or throw.
#include "calibration/calibrate.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace calibration {
namespace {

double radians(double degrees)
{
    return degrees * EIGEN_PI / 180.0;
}

// Our Go2's lidar: R_y(165 deg) R_z(-123 deg), 0.282 m ahead of the base_link origin.
Eigen::Matrix3d go2_lidar_to_base_link()
{
    return (Eigen::AngleAxisd(radians(165.0), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(radians(-123.0), Eigen::Vector3d::UnitZ()))
        .toRotationMatrix();
}

Eigen::Vector3d lidar_position()
{
    return Eigen::Vector3d(0.282, 0.0, 0.0);
}

// The body IMU's own bias, and its still accelerometer: 9.42 like our Go2's, tilted 0.5 deg about x.
Eigen::Vector3d body_imu_bias()
{
    return Eigen::Vector3d(-0.0097, 0.0108, -0.0041);  // rad/s
}

Eigen::Vector3d body_imu_still_accel()
{
    return Eigen::AngleAxisd(radians(0.5), Eigen::Vector3d::UnitX()) * Eigen::Vector3d(0.0, 0.0, 9.42);
}

// Everything a Go2 standing still gives the buffer, with every lidar range `range_offset` metres
// too long.
CalibrationData go2_data(double range_offset = 0.0)
{
    CalibrationData data;
    const Eigen::Matrix3d lidar_to_base_link = go2_lidar_to_base_link();

    // A 4 x 4 m floor 0.39 m below the lidar; the firmware copies each seen point into the base_link frame.
    for (int i = -20; i <= 20; ++i) {
        for (int j = -20; j <= 20; ++j) {
            const Eigen::Vector3d truth = lidar_to_base_link.transpose() * Eigen::Vector3d(0.1 * i, 0.1 * j, -0.39);
            const Eigen::Vector3d seen = truth * (1.0 + range_offset / truth.norm());
            data.lidar_points.push_back(seen);
            data.base_link_points.push_back(lidar_to_base_link * seen + lidar_position());
            data.floor_points.push_back(seen);
        }
    }
    data.scans = 1;

    // Still: the bias with a little noise.
    for (int i = 0; i < 1000; ++i) {
        const double noise = i % 2 == 0 ? 0.001 : -0.001;
        data.still_body_gyro.push_back(body_imu_bias() + Eigen::Vector3d::Constant(noise));
        data.still_body_accel.push_back(body_imu_still_accel());
    }
    return data;
}

Check check_named(const Calibration &calibration, const std::string &name)
{
    for (const Check &check : calibration.checks) {
        if (check.name == name) {
            return check;
        }
    }
    ADD_FAILURE() << "no check named " << name;
    return Check{};
}

TEST(Calibrate, RecoversEveryFrameOfASyntheticGo2)
{
    const Calibration c = calibrate(go2_data());

    EXPECT_LT(angle_between_deg(c.lidar_to_base_link.rotation, go2_lidar_to_base_link()), 1e-4);
    EXPECT_LT((c.lidar_to_base_link.translation - lidar_position()).norm(), 1e-9);
    EXPECT_LT(c.stance_tilt_deg, 1e-3);
    EXPECT_NEAR(c.range.offset, 0.0, 1e-6);
    EXPECT_NEAR(c.range.distance, 0.39, 1e-6);
    EXPECT_LT((c.body_gyro_bias.mean - body_imu_bias()).norm(), 1e-9);
    EXPECT_NEAR(c.accel_scale, 9.81 / 9.42, 1e-9);
    EXPECT_NEAR(c.floor_gravity_tilt_deg, 0.5, 1e-3);  // flat floor, so the same 0.5 deg as gravity
    EXPECT_TRUE(c.passed());
}

// An accelerometer that reports in g instead of m/s^2 reads 1 at rest: the scale would be 9.81.
TEST(Calibrate, FailsTheScaleCheckForAnAccelerometerInAnotherUnit)
{
    CalibrationData data = go2_data();
    for (Eigen::Vector3d &accel : data.still_body_accel) {
        accel /= 9.42;
    }

    const Calibration c = calibrate(data);

    EXPECT_NEAR(c.accel_scale, 9.81, 1e-6);
    EXPECT_FALSE(check_named(c, "body accel_scale error").passed());
    EXPECT_FALSE(c.passed());
}

// Gravity 20 deg off the floor normal: the body IMU axes are not the base_link axes, or the floor is a
// slope.
TEST(Calibrate, FailsTheFloorGravityCheckWhenGravityIsNotUp)
{
    CalibrationData data = go2_data();
    for (Eigen::Vector3d &accel : data.still_body_accel) {
        accel = Eigen::AngleAxisd(radians(20.0), Eigen::Vector3d::UnitY()) * accel;
    }

    const Calibration c = calibrate(data);

    EXPECT_FALSE(check_named(c, "floor against gravity, deg").passed());
    EXPECT_FALSE(c.passed());
}

// The firmware copies every point, offset included, so the mount fit stays exact while the floor
// bends.
TEST(Calibrate, MeasuresTheRangeOffsetFromTheFloor)
{
    const Calibration c = calibrate(go2_data(0.12));

    EXPECT_NEAR(c.range.offset, 0.12, 0.01);
    EXPECT_NEAR(c.range.distance, 0.39, 0.01);
    EXPECT_LT(angle_between_deg(c.lidar_to_base_link.rotation, go2_lidar_to_base_link()), 1e-4);
}

// The L1 sees the floor ahead only, so the bowl a range offset makes is lopsided and a plane fitted
// to it tilts. With the offset taken out first, the floor is flat again.
TEST(Calibrate, FindsALevelFloorDespiteTheRangeOffset)
{
    CalibrationData data = go2_data(0.12);
    const Eigen::Matrix3d lidar_to_base_link = go2_lidar_to_base_link();
    std::vector<Eigen::Vector3d> floor_ahead;
    for (const Eigen::Vector3d &point : data.floor_points) {
        if ((lidar_to_base_link * point + lidar_position()).x() > 0.5) {
            floor_ahead.push_back(point);
        }
    }
    data.floor_points = floor_ahead;

    const Calibration c = calibrate(data);

    EXPECT_LT(c.stance_tilt_deg, 0.01);
    EXPECT_NEAR(c.floor_gravity_tilt_deg, 0.5, 0.01);
    EXPECT_NEAR(c.range.offset, 0.12, 1e-3);  // measured along the tilted bowl it read 0.074
}

TEST(Calibrate, FailsTheStillnessCheckWhenTheRobotWasNotStill)
{
    CalibrationData data = go2_data();
    for (std::size_t i = 0; i < data.still_body_gyro.size(); ++i) {
        data.still_body_gyro[i] += Eigen::Vector3d::Constant(i % 2 == 0 ? 0.05 : -0.05);
    }

    const Calibration c = calibrate(data);

    EXPECT_FALSE(check_named(c, "stillness (body gyroscope std), rad/s").passed());
    EXPECT_FALSE(c.passed());
}

TEST(Calibrate, ThrowsWhenDataIsMissing)
{
    CalibrationData no_points = go2_data();
    no_points.lidar_points.clear();
    no_points.base_link_points.clear();
    EXPECT_THROW(calibrate(no_points), std::runtime_error);

    CalibrationData no_body_still = go2_data();
    no_body_still.still_body_gyro.clear();
    no_body_still.still_body_accel.clear();
    EXPECT_THROW(calibrate(no_body_still), std::runtime_error);

    // The same floor three times as far: outside the 0.2 to 0.7 m a standing Go2 can have.
    CalibrationData no_floor = go2_data();
    for (Eigen::Vector3d &point : no_floor.floor_points) {
        point *= 3.0;
    }
    EXPECT_THROW(calibrate(no_floor), std::runtime_error);
}

TEST(Check, PassesOnTheRightSideOfTheLimit)
{
    EXPECT_TRUE((Check{"at least", 2.0, 1.0, true}).passed());
    EXPECT_FALSE((Check{"at least", 0.5, 1.0, true}).passed());
    EXPECT_TRUE((Check{"at most", 0.5, 1.0, false}).passed());
    EXPECT_FALSE((Check{"at most", 2.0, 1.0, false}).passed());
    EXPECT_TRUE((Check{"on the limit", 1.0, 1.0, false}).passed());
}

}  // namespace
}  // namespace calibration
