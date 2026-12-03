#include "p190h1_hardware/core/linux_io.hpp"

#include <fcntl.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace p190h1
{

SpidevBus::SpidevBus(const std::vector<std::string> & devices, unsigned speed_hz)
: speed_(speed_hz)
{
  if (devices.size() != static_cast<std::size_t>(kBoards)) {
    throw std::invalid_argument("SPI デバイスは 4 つ（基板 A〜D）指定すること");
  }
  for (int b = 0; b < kBoards; ++b) {
    const auto & dev = devices[static_cast<std::size_t>(b)];
    const int fd = ::open(dev.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0) {
      throw std::runtime_error("SPI を開けない: " + dev + " (" + std::strerror(errno) + ")");
    }
    fd_[static_cast<std::size_t>(b)] = fd;
    std::uint8_t mode = SPI_MODE_0;
    std::uint8_t bits = 8;
    if (::ioctl(fd, SPI_IOC_WR_MODE, &mode) < 0 || ::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
      ::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed_) < 0)
    {
      throw std::runtime_error("SPI の設定に失敗: " + dev);
    }
  }
}

SpidevBus::~SpidevBus()
{
  for (int fd : fd_) {
    if (fd >= 0) {
      ::close(fd);
    }
  }
}

bool SpidevBus::transfer(int board, const std::uint8_t * tx, std::uint8_t * rx)
{
  spi_ioc_transfer tr{};
  tr.tx_buf = reinterpret_cast<std::uintptr_t>(tx);
  tr.rx_buf = reinterpret_cast<std::uintptr_t>(rx);
  tr.len = static_cast<std::uint32_t>(kFrameBytes);
  tr.speed_hz = speed_;
  tr.bits_per_word = 8;
  return ::ioctl(fd_[static_cast<std::size_t>(board)], SPI_IOC_MESSAGE(1), &tr) ==
         static_cast<int>(kFrameBytes);
}

GpioLine::GpioLine(const std::string & chip, int line_offset, bool output, bool initial, const char * consumer)
{
  if (line_offset < 0) {
    return;
  }
  const int cfd = ::open(chip.c_str(), O_RDWR | O_CLOEXEC);
  if (cfd < 0) {
    throw std::runtime_error("GPIO チップを開けない: " + chip);
  }
  gpio_v2_line_request req{};
  req.offsets[0] = static_cast<std::uint32_t>(line_offset);
  req.num_lines = 1;
  std::strncpy(req.consumer, consumer, sizeof(req.consumer) - 1);
  if (output) {
    req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
    req.config.num_attrs = 1;
    req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
    req.config.attrs[0].attr.values = initial ? 1u : 0u;
    req.config.attrs[0].mask = 1u;
  } else {
    req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
  }
  const int r = ::ioctl(cfd, GPIO_V2_GET_LINE_IOCTL, &req);
  ::close(cfd);
  if (r < 0) {
    throw std::runtime_error("GPIO 線を取得できない: " + chip + " line " + std::to_string(line_offset));
  }
  fd_ = req.fd;
}

GpioLine::~GpioLine()
{
  if (fd_ >= 0) {
    ::close(fd_);
  }
}

GpioLine::GpioLine(GpioLine && o) noexcept
: fd_(o.fd_)
{
  o.fd_ = -1;
}

GpioLine & GpioLine::operator=(GpioLine && o) noexcept
{
  if (this != &o) {
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = o.fd_;
    o.fd_ = -1;
  }
  return *this;
}

void GpioLine::set(bool v)
{
  if (fd_ < 0) {
    return;
  }
  gpio_v2_line_values vals{};
  vals.bits = v ? 1u : 0u;
  vals.mask = 1u;
  (void)::ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals);
}

bool GpioLine::get() const
{
  if (fd_ < 0) {
    return false;
  }
  gpio_v2_line_values vals{};
  vals.mask = 1u;
  if (::ioctl(fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &vals) < 0) {
    return false;
  }
  return (vals.bits & 1u) != 0;
}

}  // namespace p190h1
