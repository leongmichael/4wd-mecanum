#include "robot/controller.hpp"
#include "robot/hardware.hpp"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        std::cerr << "FAILED: " << message << std::endl;
        std::exit(1);
    }
}

bool near(double left, double right, double tolerance = 1e-6) {
    return std::abs(left - right) <= tolerance;
}

void test_mecanum_mix() {
    const auto forward = robot::mix_mecanum(0, 1, 0, 1);
    require(
        near(forward.front_right, 1) && near(forward.rear_right, 1) &&
            near(forward.rear_left, 1) && near(forward.front_left, 1),
        "forward mix");

    const auto strafe = robot::mix_mecanum(1, 0, 0, 1);
    require(
        near(strafe.front_right, -1) && near(strafe.rear_right, 1) &&
            near(strafe.rear_left, -1) && near(strafe.front_left, 1),
        "strafe mix");

    const auto limited = robot::mix_mecanum(1, 1, 1, 0.4);
    require(near(limited.front_left, 0.4), "normalization and speed limit");
}

void test_field_transform() {
    const auto transformed = robot::field_to_robot(0, 1, 90);
    require(near(transformed.first, 1), "field strafe at 90 degrees");
    require(near(transformed.second, 0), "field forward at 90 degrees");
}

void test_motor_reversal_stops_pwm_first() {
    robot::MockHardware hardware;
    robot::Motor motor(hardware, {1, 2, 3});
    hardware.clear_operations();
    motor.set_speed(0.5);
    hardware.clear_operations();
    motor.set_speed(-0.5);

    const std::vector<std::string> operations = hardware.operations();
    require(!operations.empty() && operations[0] == "pwm 3 0.000",
            "reversal disables PWM first");
    require(operations.back() == "pwm 3 0.500", "reversal restores PWM");
}

void test_watchdog_stops_motion() {
    auto hardware = std::make_unique<robot::MockHardware>();
    robot::RobotController controller(
        std::move(hardware),
        std::chrono::milliseconds(40),
        0);
    controller.drive(0, 1, 0, 1, false);
    require(controller.status().moving, "drive starts movement");
    std::this_thread::sleep_for(std::chrono::milliseconds(90));
    require(!controller.status().moving, "watchdog stops movement");
}

void test_gyro_heading_and_reset() {
    auto hardware = std::make_unique<robot::MockHardware>();
    robot::MockHardware* mock = hardware.get();
    robot::RobotController controller(
        std::move(hardware),
        std::chrono::milliseconds(400),
        0);
    mock->set_gyro_z_dps(90.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    require(controller.status().heading > 2.0, "gyro integrates heading");
    mock->set_gyro_z_dps(0.0);
    controller.reset_heading();
    require(std::abs(controller.status().heading) < 0.5, "heading reset");
}

}  // namespace

int main() {
    test_mecanum_mix();
    test_field_transform();
    test_motor_reversal_stops_pwm_first();
    test_watchdog_stops_motion();
    test_gyro_heading_and_reset();
    std::cout << "All C++ controller tests passed." << std::endl;
    return 0;
}
