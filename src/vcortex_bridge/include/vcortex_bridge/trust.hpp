#pragma once

#include <filesystem>
#include <string>

namespace vcortex_bridge {
    enum class Trust { kFirstUse, kKnown, kChanged };

    // trust on first use, like SSH: with no file yet the fingerprint is saved and trusted, later it must be
    // the same. Throws std::runtime_error when the file cannot be read or written.
    Trust check_fingerprint(const std::filesystem::path &file, const std::string &fingerprint);
}
