// Unit tests for trust on first use: which backend certificate the bridge accepts.
#include "vcortex_bridge/trust.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

namespace vcortex_bridge {
    namespace {

        class TrustTest : public ::testing::Test {
        protected:
            TrustTest()
                : home_(
                      std::filesystem::temp_directory_path() /
                      ("trust_test_" + std::string(::testing::UnitTest::GetInstance()->current_test_info()->name()))),
                  file_(home_ / ".vcortex" / "backend.sha256")
            {
                std::filesystem::remove_all(home_);
                std::filesystem::create_directories(home_);
            }

            ~TrustTest() override
            {
                std::filesystem::remove_all(home_);
            }

            std::filesystem::path home_;
            std::filesystem::path file_;
        };

        TEST_F(TrustTest, RemembersTheFirstCertificate)
        {
            EXPECT_EQ(check_fingerprint(file_, "aa11"), Trust::kFirstUse);
            EXPECT_EQ(check_fingerprint(file_, "aa11"), Trust::kKnown);
        }

        TEST_F(TrustTest, RefusesAnotherCertificateAndKeepsTheFirst)
        {
            check_fingerprint(file_, "aa11");

            EXPECT_EQ(check_fingerprint(file_, "bb22"), Trust::kChanged);
            EXPECT_EQ(check_fingerprint(file_, "aa11"), Trust::kKnown);
        }

        TEST_F(TrustTest, TrustsAgainOnceTheFileIsDeleted)
        {
            check_fingerprint(file_, "aa11");
            std::filesystem::remove(file_);

            EXPECT_EQ(check_fingerprint(file_, "bb22"), Trust::kFirstUse);
        }

        // an emptied file must not count as a first use
        TEST_F(TrustTest, RefusesWhenTheFileIsEmpty)
        {
            std::filesystem::create_directories(file_.parent_path());
            std::ofstream{file_};

            EXPECT_EQ(check_fingerprint(file_, "aa11"), Trust::kChanged);
        }

        TEST_F(TrustTest, ThrowsWhenItCannotRemember)
        {
            std::ofstream{home_ / ".vcortex"};  // a file where the folder should be

            EXPECT_THROW(check_fingerprint(file_, "aa11"), std::runtime_error);
        }
    }
}
