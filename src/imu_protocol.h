// 基于超核 Hipnuc IMU 二进制协议（《指令与编程手册》Rev 1.2，第 3 章）的解析层
// 帧格式: 5A A5 | LEN(2B, LSB) | CRC16(2B, LSB) | PAYLOAD(LEN B)
// CRC16-CCITT(0x1021) 计算范围: 帧头 5A A5 + LEN + PAYLOAD
#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>
#include <functional>

namespace imu {

// 单个 IMU 数据样本（HI91 浮点帧 / HI92 整型帧统一后的形式）
struct ImuSample {
    double   t = 0;              // 本机接收时刻 (s, 相对程序启动)
    uint8_t  tag = 0;            // 0x91 / 0x92
    float    acc[3]  = {0,0,0};  // HI91: G；HI92: m/s^2
    float    gyr[3]  = {0,0,0};  // deg/s
    float    mag[3]  = {0,0,0};  // uT
    float    eul[3]  = {0,0,0};  // roll, pitch, yaw (deg)
    float    quat[4] = {1,0,0,0}; // w, x, y, z
    float    temp = 0;           // degC
    float    pressure = 0;       // Pa
    uint32_t timestamp = 0;      // 模块本地时间 (ms)
    uint16_t pps_stamp = 0;      // PPS 同步时间戳 (ms)
};

// CRC16-CCITT (poly 0x1021)，手册 3.4 节例程
void crc16_update(uint16_t& crc, const uint8_t* src, size_t len);

// 帧解析状态机。
// on_ascii: 处于帧头搜索阶段时遇到的非帧头字节（模块的 ASCII 指令回显，如 LOG VERSION 输出）
class FrameParser {
public:
    using AsciiSink = std::function<void(uint8_t)>;

    explicit FrameParser(AsciiSink on_ascii = nullptr) : on_ascii_(std::move(on_ascii)) {}

    // 喂入串口字节流，返回本次是否成功解析出完整帧（结果在 last_payload() / last_frame_valid()）
    void feed(const uint8_t* data, size_t n);

    // feed 之后检查
    bool frame_ready = false;              // 本轮 feed 是否解析出完整校验通过的帧
    uint64_t crc_errors = 0;               // 累计 CRC 校验失败帧数
    const std::vector<uint8_t>& payload() const { return payload_; }   // 最后一帧的 payload
    // 本轮 feed 解析出的全部有效帧 payload（一帧数据域可含多个子数据包）
    const std::vector<std::vector<uint8_t>>& frames() const { return frames_; }

    void reset();

    static constexpr size_t kMaxPayload = 512;

private:
    enum class State { Head1, Head2, LenL, LenH, CrcL, CrcH, Payload };
    State     state_ = State::Head1;
    uint16_t  length_ = 0;
    uint16_t  crc_rx_ = 0;
    std::vector<uint8_t> payload_;
    std::vector<std::vector<uint8_t>> frames_;
    AsciiSink on_ascii_;
};

// 解析 0x91 浮点数据包（payload = 76 字节，从 tag 开始）
bool decode_hi91(const uint8_t* p, size_t len, ImuSample& out);
// 解析 0x92 整型数据包（payload = 48 字节，从 tag 开始）
bool decode_hi92(const uint8_t* p, size_t len, ImuSample& out);

// 尝试解码 payload 中若干子包（每包 = 1 字节 tag + 数据），成功解码的样本追加到 out
// 返回成功解码的数据包数量
int decode_payload(const std::vector<uint8_t>& payload, std::vector<ImuSample>& out);

// 生成 ASCII 配置指令帧（自动补 \r\n，手册第 2 章：每条命令必须以回车换行结束）
std::vector<uint8_t> make_ascii_command(const std::string& cmd);

// 四元数 -> 旋转矩阵 (行主序 3x3, body->world)
void quat_to_mat3(const float q[4], float m[9]);

} // namespace imu
