#include "robot/hardware.hpp"

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace robot {

void MockHardware::claim_output(int pin, bool initial_high) {
    std::lock_guard<std::mutex> lock(mutex_);
    operations_.push_back(
        "claim " + std::to_string(pin) + " " + (initial_high ? "1" : "0"));
}

void MockHardware::write(int pin, bool high) {
    std::lock_guard<std::mutex> lock(mutex_);
    operations_.push_back(
        "write " + std::to_string(pin) + " " + (high ? "1" : "0"));
}

void MockHardware::pwm(int pin, double duty_cycle) {
    std::ostringstream operation;
    operation << "pwm " << pin << " " << std::fixed << std::setprecision(3)
              << std::clamp(duty_cycle, 0.0, 1.0);
    std::lock_guard<std::mutex> lock(mutex_);
    operations_.push_back(operation.str());
}

bool MockHardware::imu_available() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return imu_available_;
}

int MockHardware::imu_address() const {
    return imu_available() ? 0x68 : -1;
}

double MockHardware::read_gyro_z_dps() {
    std::lock_guard<std::mutex> lock(mutex_);
    return gyro_z_dps_;
}

std::string MockHardware::name() const {
    return "mock";
}

void MockHardware::set_gyro_z_dps(double rate) {
    std::lock_guard<std::mutex> lock(mutex_);
    gyro_z_dps_ = rate;
}

void MockHardware::set_imu_available(bool available) {
    std::lock_guard<std::mutex> lock(mutex_);
    imu_available_ = available;
}

std::vector<std::string> MockHardware::operations() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return operations_;
}

void MockHardware::clear_operations() {
    std::lock_guard<std::mutex> lock(mutex_);
    operations_.clear();
}

}  // namespace robot
