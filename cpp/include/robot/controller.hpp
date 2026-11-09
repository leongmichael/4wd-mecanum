#pragma once

#include "robot/hardware.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

namespace robot {

struct WheelSpeeds {
    double front_right = 0.0;
    double rear_right = 0.0;
    double rear_left = 0.0;
    double front_left = 0.0;
};

struct ControllerStatus {
    double heading = 0.0;
    bool imu_available = false;
    bool moving = false;
    std::string backend;
};

WheelSpeeds mix_mecanum(
    double strafe,
    double forward,
    double rotation,
    double max_speed);

std::pair<double, double> field_to_robot(
    double strafe,
    double forward,
    double heading_degrees);

class Motor {
public:
    Motor(Hardware& hardware, MotorPins pins);
    ~Motor();

    Motor(const Motor&) = delete;
    Motor& operator=(const Motor&) = delete;

    void set_speed(double speed);
    void stop();

private:
    Hardware& hardware_;
    MotorPins pins_;
    int direction_ = 0;
};

class RobotController {
public:
    explicit RobotController(
        std::unique_ptr<Hardware> hardware,
        std::chrono::milliseconds watchdog_timeout = std::chrono::milliseconds(400),
        int calibration_samples = 400);
    ~RobotController();

    RobotController(const RobotController&) = delete;
    RobotController& operator=(const RobotController&) = delete;

    WheelSpeeds drive(
        double strafe,
        double forward,
        double rotation,
        double max_speed,
        bool field_centric);
    void stop();
    void reset_heading();
    ControllerStatus status() const;
    void client_disconnected();

private:
    void update_loop();
    void stop_locked();
    void apply_speeds_locked(const WheelSpeeds& speeds);

    std::unique_ptr<Hardware> hardware_;
    std::array<std::unique_ptr<Motor>, 4> motors_;
    std::chrono::milliseconds watchdog_timeout_;
    mutable std::mutex mutex_;
    std::atomic_bool shutdown_{false};
    std::thread update_thread_;
    std::chrono::steady_clock::time_point last_command_;
    bool watchdog_armed_ = false;
    bool moving_ = false;
    double heading_ = 0.0;
    double gyro_bias_ = 0.0;
};

}  // namespace robot
