#include "imu_protocol.h"

#include <cstring>
#include <cstdio>
#include <cmath>

namespace imu {

void crc16_update(uint16_t& current_crc, const uint8_t* src, size_t len) {
    uint32_t crc = current_crc;
    for (size_t j = 0; j < len; ++j) {
        uint32_t byte = src[j];
        crc ^= byte << 8;
        for (int i = 0; i < 8; ++i) {
            uint32_t temp = crc << 1;
            if (crc & 0x8000) temp ^= 0x1021;
            crc = temp;
        }
    }
    current_crc = static_cast<uint16_t>(crc);
}

void FrameParser::reset() {
    state_ = State::Head1;
    length_ = 0;
    crc_rx_ = 0;
    payload_.clear();
    frames_.clear();
    frame_ready = false;
}

void FrameParser::feed(const uint8_t* data, size_t n) {
    frame_ready = false;
    frames_.clear();
    size_t i = 0;
    while (i < n) {
        const uint8_t b = data[i++];
        switch (state_) {
        case State::Head1:
            if (b == 0x5A) {
                state_ = State::Head2;
            } else if (on_ascii_) {
                on_ascii_(b);
            }
            break;

        case State::Head2:
            if (b == 0xA5) {
                state_ = State::LenL;
            } else if (b == 0x5A) {
                // 上一个 0x5A 不是帧头，作为 ASCII 处理后保持等待 A5
                if (on_ascii_) on_ascii_(0x5A);
            } else {
                if (on_ascii_) on_ascii_(0x5A);
                if (on_ascii_) on_ascii_(b);
                state_ = State::Head1;
            }
            break;

        case State::LenL:
            length_ = b;
            state_ = State::LenH;
            break;

        case State::LenH:
            length_ |= static_cast<uint16_t>(b) << 8;
            if (length_ < 1 || length_ > kMaxPayload) {
                state_ = State::Head1; // 长度非法，重新同步
            } else {
                state_ = State::CrcL;
            }
            break;

        case State::CrcL:
            crc_rx_ = b;
            state_ = State::CrcH;
            break;

        case State::CrcH:
            crc_rx_ |= static_cast<uint16_t>(b) << 8;
            state_ = State::Payload;
            payload_.clear();
            payload_.reserve(length_);
            break;

        case State::Payload:
            payload_.push_back(b);
            if (payload_.size() == length_) {
                // 校验: 帧头(4B: 5A A5 LEN_L LEN_H) + payload
                uint8_t head[4] = {0x5A, 0xA5,
                                   static_cast<uint8_t>(length_ & 0xFF),
                                   static_cast<uint8_t>((length_ >> 8) & 0xFF)};
                uint16_t crc = 0;
                crc16_update(crc, head, 4);
                crc16_update(crc, payload_.data(), payload_.size());
                if (crc == crc_rx_) {
                    frames_.push_back(payload_);
                } else {
                    ++crc_errors;
                }
                state_ = State::Head1;
            }
            break;
        }
    }
    frame_ready = !frames_.empty();
}

bool decode_hi91(const uint8_t* p, size_t len, ImuSample& out) {
    if (len < 76) return false;
    auto r4 = [&](size_t off) { float f; std::memcpy(&f, p + off, 4); return f; };
    auto u2 = [&](size_t off) { uint16_t v; std::memcpy(&v, p + off, 2); return v; };
    auto u4 = [&](size_t off) { uint32_t v; std::memcpy(&v, p + off, 4); return v; };

    out.tag       = p[0];                                   // 0x91
    out.pps_stamp = u2(1);
    out.temp      = static_cast<int8_t>(p[3]);
    out.pressure  = r4(4);
    out.timestamp = u4(8);
    for (int k = 0; k < 3; ++k) {
        out.acc[k] = r4(12 + 4 * k);   // G
        out.gyr[k] = r4(24 + 4 * k);   // deg/s
        out.mag[k] = r4(36 + 4 * k);   // uT
    }
    out.eul[0] = r4(48);  // roll  (deg)
    out.eul[1] = r4(52);  // pitch (deg)
    out.eul[2] = r4(56);  // yaw   (deg)
    for (int k = 0; k < 4; ++k) out.quat[k] = r4(60 + 4 * k); // w,x,y,z
    return true;
}

bool decode_hi92(const uint8_t* p, size_t len, ImuSample& out) {
    if (len < 48) return false;
    auto i2 = [&](size_t off) { int16_t v; std::memcpy(&v, p + off, 2); return v; };
    auto i4 = [&](size_t off) { int32_t v; std::memcpy(&v, p + off, 4); return v; };
    auto u2 = [&](size_t off) { uint16_t v; std::memcpy(&v, p + off, 2); return v; };

    out.tag       = p[0];                                   // 0x92
    out.pps_stamp = u2(4);
    out.temp      = static_cast<int8_t>(p[3]);
    out.pressure  = static_cast<float>(static_cast<int>(i2(6)) + 100000); // Pa
    constexpr float kGyrScale = 0.001f;           // rad/s
    constexpr float kGyrToDps = 57.29577951f;
    for (int k = 0; k < 3; ++k) {
        out.gyr[k] = i2(10 + 2 * k) * kGyrScale * kGyrToDps;   // deg/s
        out.acc[k] = i2(16 + 2 * k) * 0.0048828f;              // m/s^2
        out.mag[k] = i2(22 + 2 * k) * 0.030517f;               // uT
    }
    out.eul[0] = static_cast<float>(i4(28)) * 0.001f;
    out.eul[1] = static_cast<float>(i4(32)) * 0.001f;
    out.eul[2] = static_cast<float>(i4(36)) * 0.001f;
    for (int k = 0; k < 4; ++k) out.quat[k] = static_cast<float>(i2(40 + 2 * k)) * 0.0001f;
    out.timestamp = 0;
    return true;
}

int decode_payload(const std::vector<uint8_t>& payload, std::vector<ImuSample>& out) {
    if (payload.empty()) return 0;
    int count = 0;
    size_t off = 0;
    while (off < payload.size()) {
        const uint8_t tag = payload[off];
        ImuSample s;
        bool ok = false;
        if (tag == 0x91) {
            ok = decode_hi91(payload.data() + off, payload.size() - off, s);
            if (ok) off += 76;
        } else if (tag == 0x92) {
            ok = decode_hi92(payload.data() + off, payload.size() - off, s);
            if (ok) off += 48;
        } else {
            // 未知数据包，无法确定长度，丢弃整帧剩余部分
            break;
        }
        if (!ok) break;
        out.push_back(s);
        ++count;
    }
    return count;
}

std::vector<uint8_t> make_ascii_command(const std::string& cmd) {
    std::string s = cmd;
    while (!s.empty() && (s.back() == '\r' || s.back() == '\n')) s.pop_back();
    s += "\r\n";
    return std::vector<uint8_t>(s.begin(), s.end());
}

void quat_to_mat3(const float q[4], float m[9]) {
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float xx = x * x, yy = y * y, zz = z * z;
    const float xy = x * y, xz = x * z, yz = y * z;
    const float wx = w * x, wy = w * y, wz = w * z;
    m[0] = 1 - 2 * (yy + zz); m[1] = 2 * (xy - wz);       m[2] = 2 * (xz + wy);
    m[3] = 2 * (xy + wz);     m[4] = 1 - 2 * (xx + zz);   m[5] = 2 * (yz - wx);
    m[6] = 2 * (xz - wy);     m[7] = 2 * (yz + wx);       m[8] = 1 - 2 * (xx + yy);
}

} // namespace imu
