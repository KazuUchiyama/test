// Jetson ↔ ドライバ基板（FPGA）の SPI フレーム。仕様は docs/spi_protocol.md。
// 1 周期（1 ms）に基板ごとに 1 回、96 バイトの全二重転送を行う。
// Jetson が送るのは今回の指令。基板が同時に返すのは、前回の指令を受けたあとの最新の計測値。
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace p190h1
{

constexpr std::size_t kFrameBytes = 96;
constexpr int kBoards = 4;
constexpr int kChannelsPerBoard = 24;
constexpr int kHallSlotsPerBoard = 8;
constexpr int kCoils = kBoards * kChannelsPerBoard;  // 96

constexpr std::uint16_t kCmdMagic = 0xA55A;
constexpr std::uint16_t kFbMagic = 0x5AA5;

enum CommandFlags : std::uint8_t
{
  kCmdEnable = 1u << 0,      // 0 なら FPGA は全 ch の PWM を止める
  kCmdClearFault = 1u << 1,  // ラッチした過電流などを解除
};

enum StatusBits : std::uint16_t
{
  kStDrvFault = 1u << 0,      // DRV8962 の nFAULT
  kStOverCurrent = 1u << 1,   // FPGA の過電流遮断（ラッチ）
  kStStoOff = 1u << 2,        // STO が切れている（安全回路で停止中）
  kStCrcError = 1u << 3,      // 前回の受信フレームが CRC 不一致
  kStEnabled = 1u << 4,       // PWM 出力中
  kStCmdTimeout = 1u << 5,    // 指令が 5 ms 以上来ず、FPGA が自分で止めた
};

struct CommandFrame
{
  std::uint16_t seq{0};
  std::uint8_t flags{0};
  std::array<std::int16_t, kChannelsPerBoard> current_mA{};
};

struct FeedbackFrame
{
  std::uint16_t seq_echo{0};  // 最後に正しく受けた指令の seq
  std::uint16_t status{0};
  std::array<std::int16_t, kChannelsPerBoard> current_mA{};
  std::array<std::int32_t, kHallSlotsPerBoard> hall_raw{};  // ADS131M08 の 24 bit 値（符号拡張済み）
  std::int16_t board_temp_cC{0};  // 0.01 °C
};

std::uint16_t crc16CcittFalse(const std::uint8_t * data, std::size_t len);
void encodeCommand(const CommandFrame & f, std::uint8_t * buf);
// FPGA 側の実装確認・試験用
void encodeFeedback(const FeedbackFrame & f, std::uint8_t * buf);
bool decodeCommand(const std::uint8_t * buf, CommandFrame & f);
// マジックと CRC が正しければ true
bool decodeFeedback(const std::uint8_t * buf, FeedbackFrame & f);

}  // namespace p190h1
