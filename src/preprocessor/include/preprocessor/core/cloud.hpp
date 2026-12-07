#pragma once

#include <cstdint>

namespace preprocessor {

    struct Point {
        float x = 0.0F;
        float y = 0.0F;
        float z = 0.0F;
        float intensity = 0.0F;
        std::uint16_t ring = 0;
        float time = 0.0F;
    };
}
