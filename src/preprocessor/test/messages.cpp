#include "preprocessor/shell/ros/messages.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace preprocessor {
namespace {

using sensor_msgs::msg::PointField;

// Shared setup: a two-point cloud where every field has a different value, so a
// value copied into the wrong field shows up as a wrong number.
class ConvertorTest : public ::testing::Test {
protected:
    ConvertorTest()
    {
        points_.push_back(Point{1.0F, 2.0F, 3.0F, 40.0F, 5, 0.01F});
        points_.push_back(Point{-1.5F, 0.25F, -3.75F, 90.0F, 17, 0.06F});
        header_.frame_id = "body";
        header_.stamp.sec = 1'700'000'000;
        header_.stamp.nanosec = 123'456'789;
    }

    std::vector<Point> points_;
    std_msgs::msg::Header header_;
};

TEST_F(ConvertorTest, RoundTripKeepsEveryPointAndField)
{
    const std::vector<Point> result = from_message(to_message(points_, header_));

    ASSERT_EQ(result.size(), points_.size());

    for (std::size_t i = 0; i < points_.size(); ++i) {
        // Adds "point i" to any failure message below, so you know which one broke.
        SCOPED_TRACE("point " + std::to_string(i));

        // The values are only copied, never computed, so they must come back
        // unchanged: EXPECT_FLOAT_EQ tolerates only last-bit rounding.
        EXPECT_FLOAT_EQ(result[i].x, points_[i].x);
        EXPECT_FLOAT_EQ(result[i].y, points_[i].y);
        EXPECT_FLOAT_EQ(result[i].z, points_[i].z);
        EXPECT_FLOAT_EQ(result[i].intensity, points_[i].intensity);
        EXPECT_EQ(result[i].ring, points_[i].ring);
        EXPECT_FLOAT_EQ(result[i].time, points_[i].time);
    }
}

// Packed layout, no padding: Point-LIO and RViz find the fields by name, so the
// Go2 input's gaps at bytes 12 and 22 are not needed.
TEST_F(ConvertorTest, MessageHasPackedLayout)
{
    const sensor_msgs::msg::PointCloud2 message = to_message(points_, header_);

    EXPECT_EQ(message.height, 1U);
    EXPECT_EQ(message.width, 2U);
    EXPECT_EQ(message.point_step, 22U);
    EXPECT_EQ(message.row_step, 44U);
    EXPECT_EQ(message.data.size(), 44U);
    EXPECT_FALSE(message.is_bigendian);
    EXPECT_TRUE(message.is_dense);

    // A table-driven check: one row per expected field, one loop for all rows.
    struct ExpectedField {
        std::string name;
        std::uint32_t offset;
        std::uint8_t datatype;
    };
    const ExpectedField expected[] = {
        {"x", 0, PointField::FLOAT32},          {"y", 4, PointField::FLOAT32},    {"z", 8, PointField::FLOAT32},
        {"intensity", 12, PointField::FLOAT32}, {"ring", 16, PointField::UINT16}, {"time", 18, PointField::FLOAT32},
    };

    ASSERT_EQ(message.fields.size(), std::size(expected));
    for (std::size_t i = 0; i < message.fields.size(); ++i) {
        SCOPED_TRACE("field " + expected[i].name);
        EXPECT_EQ(message.fields[i].name, expected[i].name);
        EXPECT_EQ(message.fields[i].offset, expected[i].offset);
        EXPECT_EQ(message.fields[i].datatype, expected[i].datatype);
        EXPECT_EQ(message.fields[i].count, 1U);
    }
}

TEST_F(ConvertorTest, HeaderIsCopiedAsGiven)
{
    const sensor_msgs::msg::PointCloud2 message = to_message(points_, header_);

    EXPECT_EQ(message.header.frame_id, "body");
    EXPECT_EQ(message.header.stamp.sec, 1'700'000'000);
    EXPECT_EQ(message.header.stamp.nanosec, 123'456'789U);
}

// a NaN between the two good points and an infinity after them: only the good ones are left, in order.
TEST_F(ConvertorTest, PointsNotFiniteAreDropped)
{
    std::vector<Point> input = points_;
    input.insert(input.begin() + 1, Point{std::numeric_limits<float>::quiet_NaN(), 0.0F, 0.0F, 7.0F, 1, 0.02F});
    input.push_back(Point{0.0F, 0.0F, std::numeric_limits<float>::infinity(), 8.0F, 2, 0.03F});

    const std::vector<Point> result = from_message(to_message(input, header_));

    ASSERT_EQ(result.size(), 2U);
    EXPECT_EQ(result[0].ring, points_[0].ring);
    EXPECT_EQ(result[1].ring, points_[1].ring);
}

TEST(FromMessage, EmptyMessageGivesNoPoints)
{
    EXPECT_TRUE(from_message(sensor_msgs::msg::PointCloud2{}).empty());
}

// EXPECT_THROW(statement, exception type) passes only when the statement throws
// that type of exception.
TEST_F(ConvertorTest, DataShorterThanDeclaredThrows)
{
    sensor_msgs::msg::PointCloud2 message = to_message(points_, header_);
    message.data.pop_back();  // one byte missing

    EXPECT_THROW(from_message(message), std::runtime_error);
}

TEST_F(ConvertorTest, MissingFieldThrows)
{
    sensor_msgs::msg::PointCloud2 message = to_message(points_, header_);
    message.fields.pop_back();  // drops "time"

    EXPECT_THROW(from_message(message), std::runtime_error);
}

}  // namespace
}  // namespace preprocessor
