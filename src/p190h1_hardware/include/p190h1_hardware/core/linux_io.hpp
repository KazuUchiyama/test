// Jetson（Linux）の SPI と GPIO。spidev と GPIO キャラクタデバイス（uAPI v2）を直接使うので、
// 追加のライブラリは要らない。
#pragma once

#include <array>
#include <string>
#include <vector>

#include "p190h1_hardware/core/driver.hpp"

namespace p190h1
{

class SpidevBus : public Bus
{
public:
  // devices: 基板 A〜D の順。例 {"/dev/spidev0.0", "/dev/spidev0.1", "/dev/spidev1.0", "/dev/spidev1.1"}
  SpidevBus(const std::vector<std::string> & devices, unsigned speed_hz);
  ~SpidevBus() override;
  SpidevBus(const SpidevBus &) = delete;
  SpidevBus & operator=(const SpidevBus &) = delete;
  bool transfer(int board, const std::uint8_t * tx, std::uint8_t * rx) override;

private:
  std::array<int, kBoards> fd_{{-1, -1, -1, -1}};
  unsigned speed_;
};

// 1 本の GPIO 線（出力または入力）。line_offset < 0 なら何もしない（未設定）
class GpioLine
{
public:
  GpioLine() = default;
  GpioLine(const std::string & chip, int line_offset, bool output, bool initial, const char * consumer);
  ~GpioLine();
  GpioLine(const GpioLine &) = delete;
  GpioLine & operator=(const GpioLine &) = delete;
  GpioLine(GpioLine && o) noexcept;
  GpioLine & operator=(GpioLine && o) noexcept;

  bool valid() const {return fd_ >= 0;}
  void set(bool v);
  bool get() const;

private:
  int fd_{-1};
};

}  // namespace p190h1
