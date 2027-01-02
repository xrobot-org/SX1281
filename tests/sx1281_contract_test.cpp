#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "SX1281.hpp"
#include "gpio.hpp"
#include "libxr_system.hpp"
#include "spi.hpp"

namespace
{
class StubGPIO : public LibXR::GPIO
{
 public:
  bool Read() override { return level; }
  void Write(bool value) override { level = value; }
  LibXR::ErrorCode EnableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode DisableInterrupt() override { return LibXR::ErrorCode::OK; }
  LibXR::ErrorCode SetConfig(Configuration) override { return LibXR::ErrorCode::OK; }
  bool level = false;
};

class EchoSPI : public LibXR::SPI
{
 public:
  EchoSPI() : LibXR::SPI({}, {}) {}

  LibXR::ErrorCode ReadAndWrite(LibXR::RawData rx, LibXR::ConstRawData tx, Callback cb,
                                bool in_isr) override
  {
    ++transfers;
    last_tx_size = tx.size_;
    if (rx.addr_ != nullptr && rx.size_ > 0U)
    {
      auto* dst = static_cast<uint8_t*>(rx.addr_);
      for (size_t i = 0; i < rx.size_; ++i)
      {
        dst[i] = static_cast<uint8_t>(i & 0xFFU);
      }
    }
    cb.Run(in_isr, LibXR::ErrorCode::OK);
    return LibXR::ErrorCode::OK;
  }

  LibXR::ErrorCode SetConfig(Configuration) override { return LibXR::ErrorCode::OK; }
  uint32_t GetMaxBusSpeed() const override { return 18000000U; }
  Prescaler GetMaxPrescaler() const override { return Prescaler::DIV_256; }
  LibXR::ErrorCode Transfer(bool, size_t, Callback cb, bool in_isr) override
  {
    cb.Run(in_isr, LibXR::ErrorCode::OK);
    return LibXR::ErrorCode::OK;
  }

  size_t transfers = 0;
  size_t last_tx_size = 0;
};
}  // namespace

int main()
{
  LibXR::PlatformInit();

  EchoSPI spi;
  StubGPIO nss;
  StubGPIO busy;
  busy.level = false;

  SX1281Bus bus(spi, nss, busy);
  uint8_t buf[300] = {};

  // Null pointers with non-zero length must be rejected before
  // memcpy/memset/SPI.
  assert(!bus.WriteCommand(0x80, nullptr, 1));
  assert(!bus.ReadCommand(0x12, nullptr, 1));
  assert(!bus.WriteRegisters(0x0900, nullptr, 1));
  assert(!bus.WriteBuffer(0, nullptr, 1));
  assert(!bus.ReadBuffer(0, nullptr, 1));
  assert(spi.transfers == 0);

  // Oversized transfers exceeding tx_/rx_ capacity (MAX_TRANSFER_SIZE = 259).
  assert(!bus.WriteCommand(0x80, buf, 259));
  assert(!bus.ReadCommand(0x12, buf, 258));
  assert(!bus.WriteRegisters(0x0900, buf, 257));
  assert(spi.transfers == 0);

  // Zero-size command with null params is valid.
  assert(bus.WriteCommand(0xC1, nullptr, 0));
  assert(spi.transfers == 1 && spi.last_tx_size == 1);

  // Exact boundary lengths succeed.
  assert(bus.WriteCommand(0x80, buf, 258));
  assert(spi.last_tx_size == 259);
  assert(bus.ReadCommand(0x12, buf, 257));
  assert(spi.last_tx_size == 259);
  assert(buf[0] == 2 && buf[256] == 2);
  assert(bus.WriteBuffer(0, buf, 255));
  assert(bus.ReadBuffer(0, buf, 255));

  std::fflush(nullptr);
  std::_Exit(0);
}
