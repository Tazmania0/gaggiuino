#pragma once

#include <cstdint>
#include <deque>
#include <string>

class String : public std::string {
public:
  using std::string::string;
  String(const std::string &text) : std::string(text) {}
};

inline String operator+(const String &text, uint32_t value) {
  return static_cast<const std::string &>(text) + std::to_string(value);
}

class HardwareSerial {
public:
  std::deque<uint8_t> rx;
  std::string sent;
  void (*onPrint)(HardwareSerial &) = nullptr;
  void begin(unsigned long) {}
  int available() const { return static_cast<int>(rx.size()); }
  int read() {
    if (rx.empty()) return -1;
    const int value = rx.front();
    rx.pop_front();
    return value;
  }
  void print(const String &command) {
    sent = command;
    if (onPrint) onPrint(*this);
  }
};

uint32_t millis();
void delay(unsigned long ms);
