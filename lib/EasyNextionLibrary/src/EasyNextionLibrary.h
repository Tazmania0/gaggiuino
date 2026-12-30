/*
 * Derived from Easy Nextion Library by Athanasios Seitanis (MIT).
 * See LICENSE in this library directory.
 */
#pragma once

#include "Arduino.h"
#include "NextionFrameParser.h"

class EasyNex {
public:
  explicit EasyNex(HardwareSerial &serial);
  void begin(unsigned long baud = 9600);
  void writeNum(String component, uint32_t value);
  void writeStr(String command, String text = "cmd");
  void NextionListen();
  uint32_t readNumber(String component);
  String readStr(String component);
  int readByte();
  uint32_t readyGeneration() const { return readyCount; }
  void discardPendingTouches() { pendingHead = pendingCount = 0; }

  int currentPageId = 0;
  int lastCurrentPageId = 0;

private:
  using Frame = NextionFrameParser::Frame;
  struct DeferredTouch {
    uint8_t id;
    int page;
  };
  static constexpr uint8_t touchCapacity = 8;

  Frame receive(unsigned &remaining);
  bool request(const String &component, Frame expected);
  void dispatch(Frame frame, bool deferTouch);
  void callTriggerFunction(uint8_t triggerId);

  HardwareSerial *_serial;
  NextionFrameParser parser;
  uint32_t lastByteAt = 0;
  uint32_t readyCount = 0;
  DeferredTouch pending[touchCapacity];
  uint8_t pendingHead = 0;
  uint8_t pendingCount = 0;
};
