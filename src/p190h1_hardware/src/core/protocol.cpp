#include "p190h1_hardware/core/protocol.hpp"

#include <cstring>

namespace p190h1
{
namespace
{
// 多バイト値はすべてリトルエンディアン
void put16(std::uint8_t * b, std::uint16_t v)
{
  b[0] = static_cast<std::uint8_t>(v & 0xFF);
  b[1] = static_cast<std::uint8_t>(v >> 8);
}
std::uint16_t get16(const std::uint8_t * b)
{
  return static_cast<std::uint16_t>(b[0] | (b[1] << 8));
}
void put32(std::uint8_t * b, std::uint32_t v)
{
  for (int i = 0; i < 4; ++i) {
    b[i] = static_cast<std::uint8_t>((v >> (8 * i)) & 0xFF);
  }
}
std::uint32_t get32(const std::uint8_t * b)
{
  return static_cast<std::uint32_t>(b[0]) | (static_cast<std::uint32_t>(b[1]) << 8) |
         (static_cast<std::uint32_t>(b[2]) << 16) | (static_cast<std::uint32_t>(b[3]) << 24);
}
constexpr std::size_t kCrcPos = kFrameBytes - 2;
}  // namespace

std::uint16_t crc16CcittFalse(const std::uint8_t * data, std::size_t len)
{
  std::uint16_t crc = 0xFFFF;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<std::uint16_t>(data[i] << 8);
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? static_cast<std::uint16_t>((crc << 1) ^ 0x1021) :
        static_cast<std::uint16_t>(crc << 1);
    }
  }
  return crc;
}

// 指令フレーム
//  0-1 magic 0xA55A / 2-3 seq / 4 flags / 5 予約 / 6-53 電流指令 int16 mA ×24 / 54-93 予約 0 / 94-95 CRC
void encodeCommand(const CommandFrame & f, std::uint8_t * buf)
{
  std::memset(buf, 0, kFrameBytes);
  put16(buf + 0, kCmdMagic);
  put16(buf + 2, f.seq);
  buf[4] = f.flags;
  for (int c = 0; c < kChannelsPerBoard; ++c) {
    put16(buf + 6 + 2 * c, static_cast<std::uint16_t>(f.current_mA[static_cast<std::size_t>(c)]));
  }
  put16(buf + kCrcPos, crc16CcittFalse(buf, kCrcPos));
}

bool decodeCommand(const std::uint8_t * buf, CommandFrame & f)
{
  if (get16(buf) != kCmdMagic || get16(buf + kCrcPos) != crc16CcittFalse(buf, kCrcPos)) {
    return false;
  }
  f.seq = get16(buf + 2);
  f.flags = buf[4];
  for (int c = 0; c < kChannelsPerBoard; ++c) {
    f.current_mA[static_cast<std::size_t>(c)] = static_cast<std::int16_t>(get16(buf + 6 + 2 * c));
  }
  return true;
}

// 応答フレーム
//  0-1 magic 0x5AA5 / 2-3 seq_echo / 4-5 status / 6-53 実電流 int16 mA ×24 /
//  54-85 ホール int32 ×8 / 86-87 基板温度 int16 0.01°C / 88-93 予約 / 94-95 CRC
void encodeFeedback(const FeedbackFrame & f, std::uint8_t * buf)
{
  std::memset(buf, 0, kFrameBytes);
  put16(buf + 0, kFbMagic);
  put16(buf + 2, f.seq_echo);
  put16(buf + 4, f.status);
  for (int c = 0; c < kChannelsPerBoard; ++c) {
    put16(buf + 6 + 2 * c, static_cast<std::uint16_t>(f.current_mA[static_cast<std::size_t>(c)]));
  }
  for (int h = 0; h < kHallSlotsPerBoard; ++h) {
    put32(buf + 54 + 4 * h, static_cast<std::uint32_t>(f.hall_raw[static_cast<std::size_t>(h)]));
  }
  put16(buf + 86, static_cast<std::uint16_t>(f.board_temp_cC));
  put16(buf + kCrcPos, crc16CcittFalse(buf, kCrcPos));
}

bool decodeFeedback(const std::uint8_t * buf, FeedbackFrame & f)
{
  if (get16(buf) != kFbMagic || get16(buf + kCrcPos) != crc16CcittFalse(buf, kCrcPos)) {
    return false;
  }
  f.seq_echo = get16(buf + 2);
  f.status = get16(buf + 4);
  for (int c = 0; c < kChannelsPerBoard; ++c) {
    f.current_mA[static_cast<std::size_t>(c)] = static_cast<std::int16_t>(get16(buf + 6 + 2 * c));
  }
  for (int h = 0; h < kHallSlotsPerBoard; ++h) {
    f.hall_raw[static_cast<std::size_t>(h)] = static_cast<std::int32_t>(get32(buf + 54 + 4 * h));
  }
  f.board_temp_cC = static_cast<std::int16_t>(get16(buf + 86));
  return true;
}

}  // namespace p190h1
