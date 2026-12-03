#include "preprocessor/core/imu.hpp"

namespace preprocessor {
    ImuSample correct(const ImuSample &sample, const ImuCalibration &calibration)
    {
        return ImuSample{sample.gyro - calibration.gyro_bias, sample.accel * calibration.accel_scale};
    }
}
