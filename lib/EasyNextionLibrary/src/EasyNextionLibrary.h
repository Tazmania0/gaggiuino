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
  // Distinguish transport errors from a valid reply with all bits set.
  bool readNumber(const String &component, uint32_t &value);
  bool readNumber(const String &component, uint32_t &value, uint32_t timeoutMs);
  bool startNumberRead(const char *component, uint32_t timeoutMs);
  bool takeNumberResult(uint32_t &value);
  bool takeNumberResult(uint32_t &value, bool &ok);
  bool startTextRead(const char *component, char *destination, size_t capacity, uint32_t timeoutMs);
  bool takeTextResult(bool &ok);
  // Cancels the outstanding asynchronous get, including text reads.
  void cancelNumberRead();
  bool numberChannelBusy();
  String readStr(String component);
  // Return false on a failed or oversized reply, leaving destination unchanged.
  bool readStr(const String &component, char *destination, size_t capacity);
  int readByte();
  uint32_t readyGeneration() const { return readyCount; }
  uint32_t pageGeneration() const { return pageCount; }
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
  bool request(const String &component, Frame expected, uint32_t timeoutMs);
  void expireNumberRead();
  void drainLateReply(Frame expected, uint32_t startedAt);
  bool startRead(const char *component, Frame expected, uint32_t timeoutMs);
  void finishRead(bool ok);
  void dispatch(Frame frame, bool deferTouch);
  void callTriggerFunction(uint8_t triggerId);

  HardwareSerial *_serial;
  NextionFrameParser parser;
  uint32_t lastByteAt = 0;
  uint32_t readyCount = 0;
  uint32_t pageCount = 0;
  uint32_t numberRequestedAt = 0;
  uint32_t numberTimeoutMs = 0;
  uint32_t numberResult = 0;
  uint32_t lateReplyStartedAt = 0;
  Frame lateReply = Frame::None;
  Frame pendingReply = Frame::None;
  Frame availableReply = Frame::None;
  bool replyOk = false;
  char *textDestination = nullptr;
  size_t textCapacity = 0;
  DeferredTouch pending[touchCapacity];
  uint8_t pendingHead = 0;
  uint8_t pendingCount = 0;
};
