#include "robot/controller.hpp"
#include "robot/server.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

std::atomic_bool shutdown_requested{false};

void handle_signal(int) {
    shutdown_requested.store(true);
}

struct Options {
    std::string socket_path = "/tmp/4wd-mecanum.sock";
    bool mock = false;
    int watchdog_ms = 400;
    int calibration_samples = 400;
};

Options parse_options(int argc, char** argv) {
    Options options;
    if (const char* path = std::getenv("ROBOT_SOCKET")) {
        options.socket_path = path;
    }
    for (int index = 1; index < argc; ++index) {
        const std::string argument = argv[index];
        if (argument == "--mock") {
            options.mock = true;
            options.calibration_samples = 0;
        } else if (argument == "--socket" && index + 1 < argc) {
            options.socket_path = argv[++index];
        } else if (argument == "--watchdog-ms" && index + 1 < argc) {
            options.watchdog_ms = std::stoi(argv[++index]);
        } else if (argument == "--calibration-samples" && index + 1 < argc) {
            options.calibration_samples = std::stoi(argv[++index]);
        } else {
            throw std::invalid_argument("unknown or incomplete argument: " + argument);
        }
    }
    if (options.watchdog_ms <= 0 || options.calibration_samples < 0) {
        throw std::invalid_argument("invalid watchdog or calibration setting");
    }
    return options;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);
    std::signal(SIGPIPE, SIG_IGN);

    try {
        const Options options = parse_options(argc, argv);
        std::unique_ptr<robot::Hardware> hardware;

#ifdef ROBOT_ENABLE_LGPIO
        if (!options.mock) {
            std::cout << "Opening lgpio and calibrating the stationary MPU-6050..."
                      << std::endl;
            hardware = std::make_unique<robot::LgpioHardware>();
        } else {
            hardware = std::make_unique<robot::MockHardware>();
        }
#else
        if (!options.mock) {
            std::cerr
                << "lgpio was not compiled in; starting the mock backend."
                << std::endl;
        }
        hardware = std::make_unique<robot::MockHardware>();
#endif

        robot::RobotController controller(
            std::move(hardware),
            std::chrono::milliseconds(options.watchdog_ms),
            options.calibration_samples);
        robot::UnixServer server(controller, options.socket_path);
        std::cout << "Robot controller listening on " << server.socket_path()
                  << std::endl;
        server.run(shutdown_requested);
        controller.stop();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "robot_controller: " << error.what() << std::endl;
        return 1;
    }
}
