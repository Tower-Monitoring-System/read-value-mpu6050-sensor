#pragma once
#include <stddef.h>
#include <stdint.h>

class TwoWire {
 public:
  bool available = true;
  uint8_t registers[128]{};
  unsigned beginCalls = 0;
  void setTimeOut(uint16_t) {}
  bool begin(int, int, uint32_t) { ++beginCalls; return true; }
  void beginTransmission(uint8_t address) { address_ = address; writes_ = 0; }
  void write(uint8_t value) {
    if (writes_++ == 0) reg_ = value;
    else registers[reg_] = value;
  }
  uint8_t endTransmission(bool = true) const { return available && address_ == 0x69 ? 0 : 2; }
  size_t requestFrom(uint8_t address, size_t size) {
    return available && address == 0x69 && reg_ + size <= sizeof(registers) ? size : 0;
  }
  int read() { return registers[reg_++]; }
 private:
  uint8_t address_ = 0, reg_ = 0, writes_ = 0;
};

inline TwoWire Wire;
