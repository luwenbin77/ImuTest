// Linux termios 串口封装
#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort() { close(); }

    // 打开串口（N-8-1 原始模式）
    bool open(const std::string& device, int baud);
    void close();
    bool is_open() const { return fd_ >= 0; }

    // 非阻塞读取，返回读取字节数（0=无数据，-1=错误）
    int read_bytes(uint8_t* buf, size_t cap);
    bool write_bytes(const uint8_t* data, size_t n);

    const std::string& last_error() const { return last_error_; }

    // 枚举系统上可能的串口设备（/dev/ttyUSB*、/dev/ttyACM*、/dev/ttyS*）
    static std::vector<std::string> list_ports();

private:
    int fd_ = -1;
    std::string last_error_;
};
