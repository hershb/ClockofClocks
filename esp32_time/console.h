// The Serial Monitor, also on the web page: everything the sketch prints goes to USB as
// before and into a buffer that the page collects (2026-12-25).
#pragma once
#include <Arduino.h>

class Console : public Stream {
public:
  void begin(unsigned long baud) { Serial.begin(baud); }
  int available() override { return Serial.available(); }
  int read() override { return Serial.read(); }
  int peek() override { return Serial.peek(); }
  void flush() override { Serial.flush(); }
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *data, size_t n) override {
    Serial.write(data, n);
    for (size_t i = 0; i < n; i++) buf[total++ % SIZE] = data[i];
    return n;
  }
  using Print::write;

  // Everything printed since position from (or as much of it as is still there)
  String since(uint32_t from) {
    if (from > total) from = 0;               // the ESP32 has restarted since
    if (total - from > SIZE) from = total - SIZE;
    String s;
    s.reserve(total - from + 1);
    while (from < total) s += (char)buf[from++ % SIZE];
    return s;
  }
  uint32_t total = 0;                         // characters printed since power-up

private:
  static const uint32_t SIZE = 8192;
  uint8_t buf[SIZE];
};
Console console;
#undef Serial                                 // (a macro in the ESP32 library)
#define Serial console                        // from here on Serial means both
