#include "robot/server.hpp"

#include <cerrno>
#include <cstring>
#include <iomanip>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

namespace robot {
namespace {

constexpr std::size_t kMaximumLine = 4096;

void send_all(int fd, const std::string& message) {
    std::size_t sent = 0;
    while (sent < message.size()) {
        const ssize_t result =
            ::send(fd, message.data() + sent, message.size() - sent, 0);
        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error("socket send failed");
        }
        sent += static_cast<std::size_t>(result);
    }
}

std::string safe_error(std::string message) {
    for (char& character : message) {
        if (character == '\n' || character == '\r') {
            character = ' ';
        }
    }
    return message;
}

}  // namespace

UnixServer::UnixServer(RobotController& controller, std::string socket_path)
    : controller_(controller), socket_path_(std::move(socket_path)) {
    if (socket_path_.empty() || socket_path_.size() >= sizeof(sockaddr_un::sun_path)) {
        throw std::invalid_argument("invalid Unix socket path");
    }

    server_fd_ = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (server_fd_ < 0) {
        throw std::runtime_error("failed to create Unix socket");
    }

    ::unlink(socket_path_.c_str());
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    std::strncpy(address.sun_path, socket_path_.c_str(), sizeof(address.sun_path) - 1);
    if (::bind(
            server_fd_,
            reinterpret_cast<const sockaddr*>(&address),
            sizeof(address)) < 0) {
        const std::string error = std::strerror(errno);
        ::close(server_fd_);
        server_fd_ = -1;
        throw std::runtime_error("failed to bind Unix socket: " + error);
    }
    ::chmod(socket_path_.c_str(), 0660);
    if (::listen(server_fd_, 1) < 0) {
        throw std::runtime_error("failed to listen on Unix socket");
    }
}

UnixServer::~UnixServer() {
    if (server_fd_ >= 0) {
        ::close(server_fd_);
    }
    ::unlink(socket_path_.c_str());
}

const std::string& UnixServer::socket_path() const {
    return socket_path_;
}

std::string UnixServer::process_line(const std::string& line) {
    std::istringstream input(line);
    int version = 0;
    unsigned long long request_id = 0;
    std::string operation;
    input >> version >> request_id >> operation;

    try {
        if (!input || version != 1 || operation.empty()) {
            throw std::invalid_argument("expected: 1 REQUEST_ID OPERATION");
        }

        std::ostringstream output;
        output << std::setprecision(10) << "1 " << request_id << " OK ";

        if (operation == "HELLO") {
            std::string extra;
            if (input >> extra) {
                throw std::invalid_argument("HELLO takes no arguments");
            }
            output << "HELLO 4wd-mecanum-daemon";
        } else if (operation == "DRIVE") {
            double strafe = 0.0;
            double forward = 0.0;
            double rotation = 0.0;
            double max_speed = 0.0;
            int field_centric = 0;
            std::string extra;
            if (!(input >> strafe >> forward >> rotation >> max_speed >>
                  field_centric) ||
                (input >> extra) ||
                (field_centric != 0 && field_centric != 1)) {
                throw std::invalid_argument(
                    "DRIVE requires strafe forward rotation maxSpeed fieldCentric");
            }
            const WheelSpeeds speeds = controller_.drive(
                strafe,
                forward,
                rotation,
                max_speed,
                field_centric == 1);
            const ControllerStatus status = controller_.status();
            output << "DRIVE " << speeds.front_right << " " << speeds.rear_right
                   << " " << speeds.rear_left << " " << speeds.front_left << " "
                   << status.heading << " " << (status.imu_available ? 1 : 0);
        } else if (operation == "STOP") {
            std::string extra;
            if (input >> extra) {
                throw std::invalid_argument("STOP takes no arguments");
            }
            controller_.stop();
            output << "STOP";
        } else if (operation == "STATUS") {
            std::string extra;
            if (input >> extra) {
                throw std::invalid_argument("STATUS takes no arguments");
            }
            const ControllerStatus status = controller_.status();
            output << "STATUS " << status.heading << " "
                   << (status.imu_available ? 1 : 0) << " "
                   << (status.moving ? 1 : 0) << " " << status.backend;
        } else if (operation == "RESET_HEADING") {
            std::string extra;
            if (input >> extra) {
                throw std::invalid_argument("RESET_HEADING takes no arguments");
            }
            if (!controller_.status().imu_available) {
                throw std::runtime_error("MPU-6050 heading is unavailable");
            }
            controller_.reset_heading();
            output << "RESET_HEADING 0";
        } else {
            throw std::invalid_argument("unknown operation");
        }
        output << "\n";
        return output.str();
    } catch (const std::exception& error) {
        try {
            controller_.stop();
        } catch (...) {
        }
        return "1 " + std::to_string(request_id) + " ERR " +
               safe_error(error.what()) + "\n";
    }
}

void UnixServer::serve_client(
    int client_fd,
    const std::atomic_bool& shutdown) {
    std::string buffer;
    char chunk[1024];

    try {
        while (!shutdown.load()) {
            pollfd descriptor{client_fd, POLLIN, 0};
            const int ready = ::poll(&descriptor, 1, 100);
            if (ready < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (ready == 0) {
                continue;
            }
            if ((descriptor.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0) {
                break;
            }

            const ssize_t count = ::recv(client_fd, chunk, sizeof(chunk), 0);
            if (count <= 0) {
                break;
            }
            buffer.append(chunk, static_cast<std::size_t>(count));
            if (buffer.size() > kMaximumLine && buffer.find('\n') == std::string::npos) {
                controller_.stop();
                send_all(client_fd, "1 0 ERR request exceeds 4096 bytes\n");
                break;
            }

            std::size_t newline = 0;
            while ((newline = buffer.find('\n')) != std::string::npos) {
                if (newline > kMaximumLine) {
                    controller_.stop();
                    send_all(client_fd, "1 0 ERR request exceeds 4096 bytes\n");
                    throw std::runtime_error("oversized request");
                }
                std::string line = buffer.substr(0, newline);
                buffer.erase(0, newline + 1);
                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }
                send_all(client_fd, process_line(line));
            }
        }
    } catch (...) {
    }

    controller_.client_disconnected();
}

void UnixServer::run(const std::atomic_bool& shutdown) {
    while (!shutdown.load()) {
        pollfd descriptor{server_fd_, POLLIN, 0};
        const int ready = ::poll(&descriptor, 1, 100);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error("socket poll failed");
        }
        if (ready == 0) {
            continue;
        }
        const int client_fd = ::accept(server_fd_, nullptr, nullptr);
        if (client_fd < 0) {
            if (errno == EINTR) {
                continue;
            }
            throw std::runtime_error("socket accept failed");
        }
        serve_client(client_fd, shutdown);
        ::close(client_fd);
    }
}

}  // namespace robot
