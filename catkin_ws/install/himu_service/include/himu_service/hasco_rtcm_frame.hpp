#pragma once
#include <cstddef>
#include <cstdint>

// 一条 ROS 消息只允许包含一帧完整 RTCM3，长度及 CRC24Q 均须通过检查。
inline bool hasco_valid_rtcm(const uint8_t *data, size_t size) {
  if (!data || size < 8 || size > 1029 || data[0] != 0xd3 || (data[1] & 0xfc)) return false;
  const size_t length = ((data[1] & 3) << 8) | data[2];
  if (length < 2 || size != length + 6) return false;
  uint32_t crc = 0;
  for (size_t i = 0; i < size - 3; ++i) {
    crc ^= static_cast<uint32_t>(data[i]) << 16;
    for (int bit = 0; bit < 8; ++bit) {
      crc <<= 1;
      if (crc & 0x1000000) crc ^= 0x1864cfb;
    }
  }
  const uint32_t received = (static_cast<uint32_t>(data[size - 3]) << 16)
                          | (static_cast<uint32_t>(data[size - 2]) << 8) | data[size - 1];
  return (crc & 0xffffff) == received;
}
