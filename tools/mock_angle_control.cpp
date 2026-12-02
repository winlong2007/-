#include <array>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <poll.h>
#include <csignal>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>

#include <cmath>

namespace {

constexpr std::uint8_t kSof = 0x5A;
constexpr std::uint8_t kDataLength = 9;
constexpr std::uint8_t kPacketId = 0x04;
constexpr int kBaudrate = 460800;
constexpr float kFocalLengthPx = 1706.0F;
constexpr float kMinYawErrorPx = -640.0F;
constexpr float kMaxYawErrorPx = 640.0F;
constexpr double kPi = 3.14159265358979323846;

constexpr std::uint8_t kCmdStop = 0;
constexpr std::uint8_t kCmdCorrect = 2;
constexpr std::size_t kFrameSize = 15;

volatile std::sig_atomic_t g_stop_requested = 0;

void handle_signal(int) {
    g_stop_requested = 1;
}

std::uint8_t crc8(const std::uint8_t *data, std::size_t size) {
    std::uint8_t value = 0xFF;
    for (std::size_t i = 0; i < size; ++i) {
        value ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            value = (value & 1U) != 0U
                    ? static_cast<std::uint8_t>((value >> 1U) ^ 0x8CU)
                    : static_cast<std::uint8_t>(value >> 1U);
        }
    }
    return value;
}

std::uint16_t crc16(const std::uint8_t *data, std::size_t size) {
    std::uint16_t value = 0xFFFF;
    for (std::size_t i = 0; i < size; ++i) {
        value ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            value = (value & 1U) != 0U
                    ? static_cast<std::uint16_t>((value >> 1U) ^ 0x8408U)
                    : static_cast<std::uint16_t>(value >> 1U);
        }
    }
    return value;
}

void put_le32(std::array<std::uint8_t, kFrameSize> &frame,
              std::size_t offset,
              std::uint32_t value) {
    frame[offset] = static_cast<std::uint8_t>(value & 0xFFU);
    frame[offset + 1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    frame[offset + 2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    frame[offset + 3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

std::array<std::uint8_t, kFrameSize> build_frame(
        std::uint32_t sequence,
        std::uint8_t command,
        float yaw_error_px) {
    std::array<std::uint8_t, kFrameSize> frame{};
    frame[0] = kSof;
    frame[1] = kDataLength;
    frame[2] = kPacketId;
    put_le32(frame, 4, sequence);
    frame[8] = command;

    // Python's struct.pack format uses a little-endian IEEE-754 float.
    static_assert(sizeof(float) == sizeof(std::uint32_t));
    std::uint32_t yaw_error_bits = 0;
    std::memcpy(&yaw_error_bits, &yaw_error_px, sizeof(yaw_error_px));
    put_le32(frame, 9, yaw_error_bits);

    frame[3] = crc8(frame.data(), 3);
    const std::uint16_t checksum = crc16(frame.data(), 13);
    frame[13] = static_cast<std::uint8_t>(checksum & 0xFFU);
    frame[14] = static_cast<std::uint8_t>((checksum >> 8U) & 0xFFU);
    return frame;
}

class SerialPort {
public:
    explicit SerialPort(const std::string &path) {
        fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
        if (fd_ < 0) {
            throw std::runtime_error("无法打开串口 " + path + ": " + std::strerror(errno));
        }

        try {
            configure();
        } catch (...) {
            ::close(fd_);
            fd_ = -1;
            throw;
        }
    }

    ~SerialPort() {
        if (fd_ >= 0) {
            ::close(fd_);
        }
    }

    SerialPort(const SerialPort &) = delete;
    SerialPort &operator=(const SerialPort &) = delete;

    void write(const std::uint8_t *data, std::size_t size) {
        std::size_t written = 0;
        while (written < size) {
            pollfd descriptor{fd_, POLLOUT, 0};
            const int ready = ::poll(&descriptor, 1, 200);
            if (ready < 0) {
                if (errno == EINTR) {
                    continue;
                }
                throw std::runtime_error("等待串口写入失败: " + std::string(std::strerror(errno)));
            }
            if (ready == 0) {
                throw std::runtime_error("串口写入超时");
            }
            if ((descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
                throw std::runtime_error("串口不可写");
            }

            const ssize_t count = ::write(fd_, data + written, size - written);
            if (count < 0) {
                if (errno == EINTR) {
                    continue;
                }
                throw std::runtime_error("串口写入失败: " + std::string(std::strerror(errno)));
            }
            written += static_cast<std::size_t>(count);
        }
    }

private:
    void configure() {
        termios options{};
        if (::tcgetattr(fd_, &options) != 0) {
            throw std::runtime_error("读取串口参数失败: " + std::string(std::strerror(errno)));
        }

        ::cfmakeraw(&options);
        ::cfsetispeed(&options, B460800);
        ::cfsetospeed(&options, B460800);
        options.c_cflag |= CLOCAL | CREAD;
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;
        options.c_cflag &= ~PARENB;
        options.c_cflag &= ~CSTOPB;
        options.c_cflag &= ~CRTSCTS;
        options.c_cc[VMIN] = 0;
        options.c_cc[VTIME] = 0;

        if (::tcsetattr(fd_, TCSANOW, &options) != 0) {
            throw std::runtime_error("设置串口参数失败: " + std::string(std::strerror(errno)));
        }
        ::tcflush(fd_, TCIOFLUSH);
    }

    int fd_ = -1;
};

class Controller {
public:
    explicit Controller(const std::string &path) : serial_port_(path) {}

    std::uint32_t send(std::uint8_t command, float yaw_error_px = 0.0F) {
        ++sequence_;
        const auto frame = build_frame(sequence_, command, yaw_error_px);
        serial_port_.write(frame.data(), frame.size());
        return sequence_;
    }

private:
    SerialPort serial_port_;
    std::uint32_t sequence_ = 0;
};

std::string trim(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

void print_usage(const char *program) {
    std::cerr << "用法: " << program << " --port <串口设备>\n";
}

}  // namespace

int main(int argc, char **argv) {
    std::string port;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--port" && i + 1 < argc) {
            port = argv[++i];
        } else if (argument == "-h" || argument == "--help") {
            print_usage(argv[0]);
            return 0;
        } else {
            print_usage(argv[0]);
            return 2;
        }
    }

    if (port.empty()) {
        print_usage(argv[0]);
        return 2;
    }

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    try {
        Controller controller(port);
        std::cout << "输入 yaw_error 像素差(-640~640)，s停止，q退出。每次输入只发送一帧。\n";

        bool stop_sent = false;
        std::string input;
        while (!g_stop_requested && std::getline(std::cin, input)) {
            input = trim(input);
            if (input == "s") {
                const auto sequence = controller.send(kCmdStop);
                stop_sent = true;
                std::cout << "已发送停止命令，序号 " << sequence << '\n';
                continue;
            }
            if (input == "q") {
                const auto sequence = controller.send(kCmdStop);
                stop_sent = true;
                std::cout << "已发送停止命令，序号 " << sequence << '\n';
                break;
            }

            try {
                std::size_t parsed = 0;
                const float yaw_error_px = std::stof(input, &parsed);
                if (parsed != input.size() || !std::isfinite(yaw_error_px) ||
                    yaw_error_px < kMinYawErrorPx || yaw_error_px > kMaxYawErrorPx) {
                    throw std::invalid_argument("range");
                }

                const auto sequence = controller.send(kCmdCorrect, yaw_error_px);
                stop_sent = false;
                const double delta_angle_deg =
                        std::atan(static_cast<double>(yaw_error_px) / kFocalLengthPx) * 180.0 / kPi;
                std::cout << std::fixed << std::setprecision(2)
                          << "已发送 yaw_error=" << yaw_error_px << " px，估算校准 "
                          << std::showpos << delta_angle_deg << "°，序号 " << std::noshowpos
                          << sequence << '\n';
            } catch (const std::exception &) {
                std::cout << "请输入像素差、s 或 q。\n";
            }
        }

        if (!stop_sent) {
            try {
                const auto sequence = controller.send(kCmdStop);
                std::cout << "已发送停止命令，序号 " << sequence << '\n';
            } catch (const std::exception &error) {
                std::cerr << "发送停止命令失败: " << error.what() << '\n';
            }
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }

    return 0;
}
