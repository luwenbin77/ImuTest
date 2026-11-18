// 协议自测: 使用手册 3.5 节 HI91 示例帧验证 CRC 与解码
#include "imu_protocol.h"
#include <cassert>
#include <cstdio>
#include <cmath>

int main() {
    // 手册示例: 5A A5 4C 00 14 BB 91 ... 共82字节
    const uint8_t buf[] = {
        0x5A,0xA5,0x4C,0x00,0x14,0xBB,0x91,0x08,0x15,0x23,0x09,0xA2,0xC4,0x47,0x08,0x15,
        0x1C,0x00,0xCC,0xE8,0x61,0xBE,0x9A,0x35,0x56,0x3E,0x65,0xEA,0x72,0x3F,0x31,0xD0,
        0x7C,0xBD,0x75,0xDD,0xC5,0xBB,0x6B,0xD7,0x24,0xBC,0x89,0x88,0xFC,0x40,0x01,0x00,
        0x6A,0x41,0xAB,0x2A,0x70,0xC2,0x96,0xD4,0x50,0x41,0xED,0x03,0x43,0x41,0x41,0xF4,
        0xF4,0xC2,0xCC,0xCA,0xF8,0xBE,0x73,0x6A,0x19,0xBE,0xF0,0x00,0x1C,0x3D,0x8D,0x37,
        0x5C,0x3F};
    const size_t n = sizeof(buf);

    uint16_t crc = 0;
    imu::crc16_update(crc, buf, 4);
    imu::crc16_update(crc, buf + 6, buf[2] | (buf[3] << 8));
    printf("CRC = 0x%04X (期望 0xBB14)\n", crc);
    assert(crc == 0xBB14);

    imu::FrameParser parser;
    // 分段喂入验证流式解析
    parser.feed(buf, 10);
    parser.feed(buf + 10, n - 10);
    assert(parser.frame_ready && parser.payload().size() == 76 && parser.crc_errors == 0);

    std::vector<imu::ImuSample> out;
    assert(imu::decode_payload(parser.payload(), out) == 1);
    const auto& s = out[0];

    printf("tag=%02X pps=%u temp=%.0f pressure=%.1f ts=%u\n",
           s.tag, s.pps_stamp, s.temp, s.pressure, s.timestamp);
    printf("acc = %9.6f %9.6f %9.6f (期望 -0.2206 0.2092 0.9489)\n", s.acc[0], s.acc[1], s.acc[2]);
    printf("gyr = %9.6f %9.6f %9.6f\n", s.gyr[0], s.gyr[1], s.gyr[2]);
    printf("mag = %9.4f %9.4f %9.4f (期望 7.8917 14.625 -60.0417)\n", s.mag[0], s.mag[1], s.mag[2]);
    printf("eul = %9.4f %9.4f %9.4f (期望 13.0519 12.1885 -122.477)\n", s.eul[0], s.eul[1], s.eul[2]);
    printf("quat= %9.6f %9.6f %9.6f %9.6f\n", s.quat[0], s.quat[1], s.quat[2], s.quat[3]);

    assert(std::abs(s.acc[0] + 0.220615f) < 1e-4);
    assert(std::abs(s.acc[1] - 0.209189f) < 1e-4);
    assert(std::abs(s.acc[2] - 0.948889f) < 1e-4);
    assert(std::abs(s.mag[0] - 7.89167f) < 1e-3);
    assert(std::abs(s.eul[0] - 13.0519f) < 1e-3);
    assert(std::abs(s.eul[2] + 122.477f) < 1e-2);
    assert(s.temp == 35 && s.pressure > 100000 && s.timestamp == 1840392);

    // ASCII 指令帧
    auto cmd = imu::make_ascii_command("LOG HI91 ONTIME 0.01");
    assert(cmd.size() == 20 && cmd.back() == '\n' && cmd[cmd.size()-2] == '\r');

    printf("ALL TESTS PASSED\n");
    return 0;
}
