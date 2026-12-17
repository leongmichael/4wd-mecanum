#include "robot/controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace robot {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::array<MotorPins, 4> kMotorPins{{
    {27, 17, 18},  // front right, motor 1
    {6, 5, 12},    // rear right, motor 2
    {26, 21, 19},  // rear left, motor 3
    {20, 16, 13},  // front left, motor 4
}};

double control_value(double value, const char* name) {
    if (!std::isfinite(value) || value < -1.0 || value > 1.0) {
        throw std::invalid_argument(std::string(name) + " must be between -1 and 1");
    }
    return value;
}

}  // namespace

WheelSpeeds mix_mecanum(
    double strafe,
    double forward,
    double rotation,
    double max_speed) {
    const double x = control_value(strafe, "strafe");
    const double y = control_value(forward, "forward");
    const double turn = control_value(rotation, "rotation");
    if (!std::isfinite(max_speed) || max_speed < 0.0 || max_speed > 1.0) {
        throw std::invalid_argument("max_speed must be between 0 and 1");
    }

    WheelSpeeds speeds{
        y - x - turn,
        y + x - turn,
        y - x + turn,
        y + x + turn,
    };
    const double scale = std::max(
        {1.0,
         std::abs(speeds.front_right),
         std::abs(speeds.rear_right),
         std::abs(speeds.rear_left),
         std::abs(speeds.front_left)});
    speeds.front_right = speeds.front_right / scale * max_speed;
    speeds.rear_right = speeds.rear_right / scale * max_speed;
    speeds.rear_left = speeds.rear_left / scale * max_speed;
    speeds.front_left = speeds.front_left / scale * max_speed;
    return speeds;
}

std::pair<double, double> field_to_robot(
    double strafe,
    double forward,
    double heading_degrees) {
    const double x = control_value(strafe, "strafe");
    const double y = control_value(forward, "forward");
    if (!std::isfinite(heading_degrees)) {
        throw std::invalid_argument("heading must be finite");
    }
    const double heading = heading_degrees * kPi / 180.0;
    return {
        x * std::cos(heading) + y * std::sin(heading),
        -x * std::sin(heading) + y * std::cos(heading),
    };
}

Motor::Motor(Hardware& hardware, MotorPins pins)
    : hardware_(hardware), pins_(pins) {
    hardware_.claim_output(pins_.enable, false);
    hardware_.claim_output(pins_.forward, false);
    hardware_.claim_output(pins_.backward, false);
    hardware_.pwm(pins_.enable, 0.0);
}

Motor::~Motor() {
    try {
        stop();
    } catch (...) {
    }
}

void Motor::set_speed(double speed) {
    control_value(speed, "motor speed");
    const int new_direction = speed > 0.0 ? 1 : (speed < 0.0 ? -1 : 0);

    if (new_direction != direction_) {
        hardware_.pwm(pins_.enable, 0.0);
        if (direction_ != 0 && new_direction != 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        hardware_.write(pins_.forward, new_direction > 0);
        hardware_.write(pins_.backward, new_direction < 0);
        direction_ = new_direction;
    }

    hardware_.pwm(pins_.enable, std::abs(speed));
}

void Motor::stop() {
    hardware_.pwm(pins_.enable, 0.0);
    hardware_.write(pins_.forward, false);
    hardware_.write(pins_.backward, false);
    direction_ = 0;
}

RobotController::RobotController(
    std::unique_ptr<Hardware> hardware,
    std::chrono::milliseconds watchdog_timeout,
    int calibration_samples)
    : hardware_(std::move(hardware)),
      watchdog_timeout_(watchdog_timeout),
      last_command_(std::chrono::steady_clock::now()) {
    if (!hardware_) {
        throw std::invalid_argument("hardware backend is required");
    }
    for (std::size_t index = 0; index < motors_.size(); ++index) {
        motors_[index] = std::make_unique<Motor>(*hardware_, kMotorPins[index]);
    }

    if (hardware_->imu_available() && calibration_samples > 0) {
        double total = 0.0;
        for (int sample = 0; sample < calibration_samples; ++sample) {
            total += hardware_->read_gyro_z_dps();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        gyro_bias_ = total / calibration_samples;
    }
    update_thread_ = std::thread(&RobotController::update_loop, this);
}

RobotController::~RobotController() {
    shutdown_.store(true);
    if (update_thread_.joinable()) {
        update_thread_.join();
    }
    try {
        stop();
    } catch (...) {
    }
}

WheelSpeeds RobotController::drive(
    double strafe,
    double forward,
    double rotation,
    double max_speed,
    bool field_centric) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (field_centric) {
        if (!hardware_->imu_available()) {
            throw std::runtime_error("MPU-6050 heading is unavailable");
        }
        const auto robot_vector = field_to_robot(strafe, forward, heading_);
        strafe = robot_vector.first;
        forward = robot_vector.second;
    }
    const WheelSpeeds speeds = mix_mecanum(strafe, forward, rotation, max_speed);
    try {
        apply_speeds_locked(speeds);
    } catch (...) {
        try {
            stop_locked();
        } catch (...) {
            watchdog_armed_ = false;
            moving_ = false;
        }
        throw;
    }
    last_command_ = std::chrono::steady_clock::now();
    watchdog_armed_ = true;
    moving_ = std::abs(speeds.front_right) > 0.0 ||
              std::abs(speeds.rear_right) > 0.0 ||
              std::abs(speeds.rear_left) > 0.0 ||
              std::abs(speeds.front_left) > 0.0;
    return speeds;
}

void RobotController::apply_speeds_locked(const WheelSpeeds& speeds) {
    motors_[0]->set_speed(speeds.front_right);
    motors_[1]->set_speed(speeds.rear_right);
    motors_[2]->set_speed(speeds.rear_left);
    motors_[3]->set_speed(speeds.front_left);
}

void RobotController::stop_locked() {
    for (auto& motor : motors_) {
        motor->stop();
    }
    moving_ = false;
    watchdog_armed_ = false;
}

void RobotController::stop() {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_locked();
}

void RobotController::reset_heading() {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_locked();
    heading_ = 0.0;
}

ControllerStatus RobotController::status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return {
        heading_,
        hardware_->imu_available(),
        moving_,
        hardware_->name(),
    };
}

void RobotController::client_disconnected() {
    stop();
}

void RobotController::update_loop() {
    auto previous_time = std::chrono::steady_clock::now();
    while (!shutdown_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        const auto now = std::chrono::steady_clock::now();
        const double elapsed =
            std::chrono::duration<double>(now - previous_time).count();
        previous_time = now;

        double gyro_rate = 0.0;
        bool gyro_read = false;
        if (hardware_->imu_available()) {
            try {
                gyro_rate = hardware_->read_gyro_z_dps();
                gyro_read = true;
            } catch (...) {
            }
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (gyro_read) {
            heading_ += (gyro_rate - gyro_bias_) * elapsed;
            heading_ = std::fmod(heading_ + 180.0, 360.0);
            if (heading_ < 0.0) {
                heading_ += 360.0;
            }
            heading_ -= 180.0;
        }
        if (watchdog_armed_ && now - last_command_ > watchdog_timeout_) {
            try {
                stop_locked();
            } catch (...) {
                watchdog_armed_ = false;
                moving_ = false;
            }
        }
    }
}

}  // namespace robot
