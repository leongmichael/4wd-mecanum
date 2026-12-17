#include "robot/hardware.hpp"

#include <lgpio.h>

#include <algorithm>
#include <stdexcept>

namespace robot {
namespace {

void require_success(int result, const char* operation) {
    if (result < 0) {
        throw std::runtime_error(
            std::string(operation) + " failed with lgpio error " +
            std::to_string(result));
    }
}

}  // namespace

LgpioHardware::LgpioHardware(int gpio_chip, int i2c_bus) {
    gpio_handle_ = lgGpiochipOpen(gpio_chip);
    require_success(gpio_handle_, "lgGpiochipOpen");

    try {
        for (const int address : {0x68, 0x69}) {
            const int handle = lgI2cOpen(i2c_bus, address, 0);
            if (handle < 0) {
                continue;
            }
            const int identity = lgI2cReadByteData(handle, 0x75);
            if (identity == 0x68) {
                i2c_handle_ = handle;
                imu_address_ = address;
                break;
            }
            lgI2cClose(handle);
        }

        if (i2c_handle_ >= 0) {
            require_success(
                lgI2cWriteByteData(i2c_handle_, 0x6B, 0x01),
                "MPU-6050 wake");
            require_success(
                lgI2cWriteByteData(i2c_handle_, 0x1A, 0x03),
                "MPU-6050 filter configuration");
            require_success(
                lgI2cWriteByteData(i2c_handle_, 0x1B, 0x00),
                "MPU-6050 gyro configuration");
        }
    } catch (...) {
        if (i2c_handle_ >= 0) {
            lgI2cClose(i2c_handle_);
            i2c_handle_ = -1;
        }
        lgGpiochipClose(gpio_handle_);
        gpio_handle_ = -1;
        throw;
    }
}

LgpioHardware::~LgpioHardware() {
    for (const int pin : claimed_pins_) {
        lgGpioWrite(gpio_handle_, pin, 0);
        lgGpioFree(gpio_handle_, pin);
    }
    if (i2c_handle_ >= 0) {
        lgI2cClose(i2c_handle_);
    }
    if (gpio_handle_ >= 0) {
        lgGpiochipClose(gpio_handle_);
    }
}

void LgpioHardware::claim_output(int pin, bool initial_high) {
    require_success(
        lgGpioClaimOutput(gpio_handle_, 0, pin, initial_high ? 1 : 0),
        "lgGpioClaimOutput");
    claimed_pins_.push_back(pin);
}

void LgpioHardware::write(int pin, bool high) {
    require_success(
        lgGpioWrite(gpio_handle_, pin, high ? 1 : 0),
        "lgGpioWrite");
}

void LgpioHardware::pwm(int pin, double duty_cycle) {
    const double duty_percent = std::clamp(duty_cycle, 0.0, 1.0) * 100.0;
    require_success(
        lgTxPwm(gpio_handle_, pin, 1000.0, duty_percent, 0, 0),
        "lgTxPwm");
}

bool LgpioHardware::imu_available() const {
    return i2c_handle_ >= 0;
}

int LgpioHardware::imu_address() const {
    return imu_address_;
}

double LgpioHardware::read_gyro_z_dps() {
    if (i2c_handle_ < 0) {
        throw std::runtime_error("MPU-6050 is unavailable");
    }
    char data[2]{};
    const int count =
        lgI2cReadI2CBlockData(i2c_handle_, 0x47, data, sizeof(data));
    if (count != 2) {
        throw std::runtime_error("failed to read MPU-6050 Z gyro");
    }
    const auto high = static_cast<unsigned char>(data[0]);
    const auto low = static_cast<unsigned char>(data[1]);
    int value = (static_cast<int>(high) << 8) | static_cast<int>(low);
    if ((value & 0x8000) != 0) {
        value -= 65536;
    }
    return static_cast<double>(value) / 131.0;
}

std::string LgpioHardware::name() const {
    return "lgpio";
}

}  // namespace robot
