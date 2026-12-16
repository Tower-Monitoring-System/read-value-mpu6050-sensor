#pragma once
struct MockSerial {
  void println(const char*) {}
};
inline MockSerial Serial;
