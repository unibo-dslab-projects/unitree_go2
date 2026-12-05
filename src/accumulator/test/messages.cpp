// Unit tests for the PointCloud2 conversion.
#include "accumulator/shell/ros/messages.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace accumulator {
    namespace {

        using sensor_msgs::msg::PointField;

        // every field has a different value, so a value copied into the wrong field shows
        const std::vector<Voxel> kTwoVoxels{
            Voxel{Point{1.0F, 2.0F, 3.0F, 40.0F}, 5},
            Voxel{Point{-1.5F, 0.25F, -3.75F, 90.0F}, 17},
        };

        TEST(Messages, RoundTripKeepsEveryPoint)
        {
            const std::vector<Point> result = from_message(to_message(kTwoVoxels, std_msgs::msg::Header{}));

            ASSERT_EQ(result.size(), kTwoVoxels.size());
            for (std::size_t i = 0; i < kTwoVoxels.size(); ++i) {
                SCOPED_TRACE("point " + std::to_string(i));
                EXPECT_FLOAT_EQ(result[i].x, kTwoVoxels[i].mean.x);
                EXPECT_FLOAT_EQ(result[i].y, kTwoVoxels[i].mean.y);
                EXPECT_FLOAT_EQ(result[i].z, kTwoVoxels[i].mean.z);
                EXPECT_FLOAT_EQ(result[i].intensity, kTwoVoxels[i].mean.intensity);
            }
        }

        // vCortex reads the map at these offsets: the layout is a contract, not a detail
        TEST(Messages, MapLayoutIsWhatVcortexReads)
        {
            const sensor_msgs::msg::PointCloud2 message = to_message(kTwoVoxels, std_msgs::msg::Header{});

            EXPECT_EQ(message.height, 1U);
            EXPECT_EQ(message.width, 2U);
            EXPECT_EQ(message.point_step, 20U);
            EXPECT_EQ(message.data.size(), 40U);
            EXPECT_TRUE(message.is_dense);

            struct ExpectedField {
                std::string name;
                std::uint32_t offset;
                std::uint8_t datatype;
            };
            const ExpectedField expected[] = {
                {"x", 0, PointField::FLOAT32},
                {"y", 4, PointField::FLOAT32},
                {"z", 8, PointField::FLOAT32},
                {"intensity", 12, PointField::FLOAT32},
                {"num_scan_seen", 16, PointField::UINT32},
            };
            ASSERT_EQ(message.fields.size(), std::size(expected));
            for (std::size_t i = 0; i < message.fields.size(); ++i) {
                SCOPED_TRACE("field " + expected[i].name);
                EXPECT_EQ(message.fields[i].name, expected[i].name);
                EXPECT_EQ(message.fields[i].offset, expected[i].offset);
                EXPECT_EQ(message.fields[i].datatype, expected[i].datatype);
            }

            std::uint32_t second_num_scan_seen = 0;
            std::memcpy(&second_num_scan_seen, &message.data[20 + 16], sizeof(second_num_scan_seen));
            EXPECT_EQ(second_num_scan_seen, 17U);
        }

        // one NaN would turn the whole cube's mean into NaN for good
        TEST(Messages, PointsNotFiniteAreDropped)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            const float infinity = std::numeric_limits<float>::infinity();
            const std::vector<Voxel> input{
                Voxel{Point{nan, 0.0F, 0.0F, 1.0F}},
                Voxel{Point{0.01F, 0.0F, 0.0F, 2.0F}},
                Voxel{Point{0.0F, infinity, 0.0F, 3.0F}},
            };

            const std::vector<Point> result = from_message(to_message(input, std_msgs::msg::Header{}));

            ASSERT_EQ(result.size(), 1U);
            EXPECT_FLOAT_EQ(result[0].intensity, 2.0F);
        }

        TEST(Messages, EmptyCloudGivesNoPoints)
        {
            EXPECT_TRUE(from_message(to_message({}, std_msgs::msg::Header{})).empty());
        }

        TEST(Messages, CloudShorterThanDeclaredIsRefused)
        {
            sensor_msgs::msg::PointCloud2 message = to_message(kTwoVoxels, std_msgs::msg::Header{});
            message.data.pop_back();  // one byte missing

            EXPECT_THROW(from_message(message), std::runtime_error);
        }

    }  // namespace
}  // namespace accumulator
