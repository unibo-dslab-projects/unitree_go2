// Unit tests for the files written on exit: the run folder and map.pcd.
#include "accumulator/shell/io/map_io.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace accumulator {
    namespace {

        class MapIoTest : public ::testing::Test {
        protected:
            MapIoTest()
                : output_dir_(
                      std::filesystem::temp_directory_path() /
                      ("accumulator_test_" +
                       std::string(::testing::UnitTest::GetInstance()->current_test_info()->name())))
            {
                std::filesystem::remove_all(output_dir_);
            }

            ~MapIoTest() override
            {
                std::filesystem::remove_all(output_dir_);
            }

            std::filesystem::path output_dir_;
        };

        // a second run that started in the same second must not overwrite the first
        TEST_F(MapIoTest, RunFolderGetsASuffixWhenTheNameIsTaken)
        {
            EXPECT_EQ(make_run_folder(output_dir_, 0).filename(), "1970-01-01T00:00:00");
            EXPECT_EQ(make_run_folder(output_dir_, 0).filename(), "1970-01-01T00:00:00_1");
            EXPECT_EQ(make_run_folder(output_dir_, 0).filename(), "1970-01-01T00:00:00_2");
        }

        // vCortex reads map.pcd offline: the header and the scan count are a contract
        TEST_F(MapIoTest, SavedMapKeepsTheScanCount)
        {
            std::filesystem::create_directories(output_dir_);
            const std::filesystem::path file = output_dir_ / "map.pcd";

            save_pcd(file, {Voxel{Point{1.0F, 2.0F, 3.0F, 4.0F}, 7}});

            std::ifstream in(file, std::ios::binary);
            const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            EXPECT_NE(content.find("FIELDS x y z intensity num_scan_seen\n"), std::string::npos);
            EXPECT_NE(content.find("TYPE F F F F U\n"), std::string::npos);
            EXPECT_NE(content.find("POINTS 1\n"), std::string::npos);

            const std::string data_line = "DATA binary\n";
            const std::size_t data_start = content.find(data_line) + data_line.size();
            ASSERT_EQ(content.size(), data_start + 20);
            std::uint32_t num_scan_seen = 0;
            std::memcpy(&num_scan_seen, content.data() + data_start + 16, sizeof(num_scan_seen));
            EXPECT_EQ(num_scan_seen, 7U);
        }

    }  // namespace
}  // namespace accumulator
