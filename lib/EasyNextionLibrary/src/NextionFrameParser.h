#pragma once

#include <stddef.h>
#include <stdint.h>

class NextionFrameParser {
public:
  enum class Frame : uint8_t { None, Page, Trigger, Number, Text, Ready, Error, Other };
  static constexpr size_t maxTextLength = 255;

  Frame consume(uint8_t byte);
  void reset();
  bool partial() const { return state != State::Header; }
  uint32_t number() const { return value; }
  const char* text() const { return textBuffer; }

private:
  enum class State : uint8_t {
    Header, CustomLength, CustomGroup, CustomId, DiscardCustom,
    ZeroStatus, Payload, Terminator, Text
  };

  void start(uint8_t byte);
  void appendText(uint8_t byte);
  State state = State::Header;
  Frame result = Frame::None;
  uint8_t remaining = 0;
  uint8_t ffCount = 0;
  uint32_t value = 0;
  char textBuffer[maxTextLength + 1] = {};
  size_t textLength = 0;
  bool textInvalid = false;
};
