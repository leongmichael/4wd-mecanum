#pragma once

#include <mutex>
#include <string>
#include <vector>

namespace robot {

struct MotorPins {
    int forward;
    int backward;
    int enable;
};

class Hardware {
public:
    virtual ~Hardware() = default;
    virtual void claim_output(int pin, bool initial_high) = 0;
    virtual void write(int pin, bool high) = 0;
    virtual void pwm(int pin, double duty_cycle) = 0;
    virtual bool imu_available() const = 0;
    virtual int imu_address() const = 0;
    virtual double read_gyro_z_dps() = 0;
    virtual std::string name() const = 0;
};

class MockHardware final : public Hardware {
public:
    void claim_output(int pin, bool initial_high) override;
    void write(int pin, bool high) override;
    void pwm(int pin, double duty_cycle) override;
    bool imu_available() const override;
    int imu_address() const override;
    double read_gyro_z_dps() override;
    std::string name() const override;

    void set_gyro_z_dps(double rate);
    void set_imu_available(bool available);
    std::vector<std::string> operations() const;
    void clear_operations();

private:
    mutable std::mutex mutex_;
    std::vector<std::string> operations_;
    double gyro_z_dps_ = 0.0;
    bool imu_available_ = true;
};

#ifdef ROBOT_ENABLE_LGPIO
class LgpioHardware final : public Hardware {
public:
    LgpioHardware(int gpio_chip = 0, int i2c_bus = 1);
    ~LgpioHardware() override;

    void claim_output(int pin, bool initial_high) override;
    void write(int pin, bool high) override;
    void pwm(int pin, double duty_cycle) override;
    bool imu_available() const override;
    int imu_address() const override;
    double read_gyro_z_dps() override;
    std::string name() const override;

private:
    int gpio_handle_ = -1;
    int i2c_handle_ = -1;
    int imu_address_ = -1;
    std::vector<int> claimed_pins_;
};
#endif

}  // namespace robot
