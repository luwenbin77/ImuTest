#include "serial_port.h"

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <dirent.h>
#include <algorithm>
#include <cstring>
#include <cerrno>

static speed_t baud_to_constant(int baud) {
    switch (baud) {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default:     return B115200;
    }
}

bool SerialPort::open(const std::string& device, int baud) {
    close();
    last_error_.clear();

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        last_error_ = "打开 " + device + " 失败: " + std::strerror(errno);
        return false;
    }

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
        last_error_ = std::string("tcgetattr 失败: ") + std::strerror(errno);
        close();
        return false;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~PARENB;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 0;

    const speed_t sp = baud_to_constant(baud);
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);

    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
        last_error_ = std::string("tcsetattr 失败: ") + std::strerror(errno);
        close();
        return false;
    }
    tcflush(fd_, TCIOFLUSH);
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

int SerialPort::read_bytes(uint8_t* buf, size_t cap) {
    if (fd_ < 0) return -1;
    const ssize_t n = ::read(fd_, buf, cap);
    if (n > 0) return static_cast<int>(n);
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return -1;
    return 0;
}

bool SerialPort::write_bytes(const uint8_t* data, size_t n) {
    if (fd_ < 0) return false;
    size_t sent = 0;
    while (sent < n) {
        const ssize_t w = ::write(fd_, data + sent, n - sent);
        if (w < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
            last_error_ = std::strerror(errno);
            return false;
        }
        sent += static_cast<size_t>(w);
    }
    return true;
}

std::vector<std::string> SerialPort::list_ports() {
    // 内置串口（ttyS*）即使没接设备节点也存在，需通过调制解调控制线的
    // 载波/DSR/CTS 信号判断是否有真实设备接入；无信号的空口直接过滤掉。
    // USB 适配器（ttyUSB*/ttyACM*）只有插入硬件才会枚举出来，始终显示。
    auto tty_s_has_device = [](const std::string& dev) -> bool {
        int fd = ::open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd < 0) return errno == EBUSY; // 被占用说明确实有程序在用它
        int modem = 0;
        const bool present = ::ioctl(fd, TIOCMGET, &modem) == 0 &&
                             (modem & (TIOCM_CAR | TIOCM_DSR | TIOCM_CTS)) != 0;
        ::close(fd);
        return present;
    };

    auto add_if_real = [&](std::vector<std::string>& out, const std::string& name) {
        const bool usb = name.rfind("ttyUSB", 0) == 0 || name.rfind("ttyACM", 0) == 0;
        const bool legacy = name.rfind("ttyS", 0) == 0;
        if (!usb && !legacy) return;
        if (legacy && !tty_s_has_device("/dev/" + name)) return;
        out.push_back("/dev/" + name);
    };

    std::vector<std::string> ports;
    // 优先通过 /sys/class/tty 找到真实设备（有 device 目录的）
    DIR* d = opendir("/sys/class/tty");
    if (d) {
        dirent* e = nullptr;
        while ((e = readdir(d)) != nullptr) {
            const std::string name = e->d_name;
            std::string dev = "/sys/class/tty/" + name + "/device";
            if (access(dev.c_str(), F_OK) == 0)
                add_if_real(ports, name);
        }
        closedir(d);
    }
    // 补充 /dev 下直接扫描（某些环境 /sys 不可用）
    if (ports.empty()) {
        DIR* dd = opendir("/dev");
        if (dd) {
            dirent* e = nullptr;
            while ((e = readdir(dd)) != nullptr)
                add_if_real(ports, e->d_name);
            closedir(dd);
        }
    }
    // USB/ACM 排前面
    std::sort(ports.begin(), ports.end(), [](const std::string& a, const std::string& b) {
        const bool ua = a.rfind("ttyUSB", 0) == 0 || a.rfind("ttyACM", 0) == 0;
        const bool ub = b.rfind("ttyUSB", 0) == 0 || b.rfind("ttyACM", 0) == 0;
        if (ua != ub) return ua;
        return a < b;
    });
    return ports;
}
