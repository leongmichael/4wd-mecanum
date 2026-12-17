#pragma once

#include "robot/controller.hpp"

#include <atomic>
#include <string>

namespace robot {

class UnixServer {
public:
    UnixServer(RobotController& controller, std::string socket_path);
    ~UnixServer();

    UnixServer(const UnixServer&) = delete;
    UnixServer& operator=(const UnixServer&) = delete;

    void run(const std::atomic_bool& shutdown);
    const std::string& socket_path() const;

private:
    std::string process_line(const std::string& line);
    void serve_client(int client_fd, const std::atomic_bool& shutdown);

    RobotController& controller_;
    std::string socket_path_;
    int server_fd_ = -1;
};

}  // namespace robot
