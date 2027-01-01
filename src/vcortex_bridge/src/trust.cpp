#include "vcortex_bridge/trust.hpp"

#include <fstream>
#include <stdexcept>

namespace vcortex_bridge {
    Trust check_fingerprint(const std::filesystem::path &file, const std::string &fingerprint)
    {
        if (std::filesystem::exists(file)) {
            std::ifstream in(file);
            if (!in) {
                throw std::runtime_error("cannot read " + file.string());
            }
            std::string saved;
            in >> saved;
            return saved == fingerprint ? Trust::kKnown : Trust::kChanged;
        }

        std::filesystem::create_directories(file.parent_path());
        std::ofstream out(file);
        out << fingerprint << std::endl;
        if (!out) {
            std::filesystem::remove(file);  // a half-written one would refuse the right backend for ever
            throw std::runtime_error("cannot write " + file.string());
        }
        return Trust::kFirstUse;
    }
}
