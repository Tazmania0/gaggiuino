/*
 * Derived from Easy Nextion Library by Athanasios Seitanis (MIT).
 * See LICENSE in this library directory.
 */
#include "EasyNextionLibrary.h"
#include <string.h>

namespace {
constexpr char terminator[] = "\xFF\xFF\xFF";
constexpr uint32_t replyTimeoutMs = 400;
constexpr uint32_t partialFrameTimeoutMs = 25;
constexpr unsigned listenBudget = 32;
constexpr unsigned requestDrainBudget = 256;
}

EasyNex::EasyNex(HardwareSerial &serial) : _serial(&serial) {}

void EasyNex::begin(unsigned long baud) {
  _serial->begin(baud);
  delay(100);
  parser.reset();
  pendingHead = pendingCount = 0;
  readyCount = 0;
  pageCount = 0;
  pendingReply = availableReply = lateReply = Frame::None;
  currentPageId = lastCurrentPageId = 0;
  for (unsigned i = 0; i < requestDrainBudget && _serial->available(); ++i) _serial->read();
}

void EasyNex::writeNum(String component, uint32_t value) {
  _serial->print(component + "=" + value + terminator);
}

void EasyNex::writeStr(String command, String text) {
  if (text == "cmd") {
    _serial->print(command + terminator);
  } else {
    _serial->print(command + "=\"" + text + "\"" + terminator);
  }
}

int EasyNex::readByte() {
  // Startup and transparent transfers use raw reads outside the frame parser.
  parser.reset();
  return _serial->read();
}

EasyNex::Frame EasyNex::receive(unsigned &remaining) {
  while (remaining != 0 && _serial->available()) {
    const int byte = _serial->read();
    if (byte < 0) break;
    --remaining;
    lastByteAt = millis();
    const Frame frame = parser.consume(static_cast<uint8_t>(byte));
    if (frame != Frame::None) return frame;
  }
  // Keep fragments across calls while more bytes are arriving, but don't
  // carry an abandoned frame into a subsequent request indefinitely.
  if (!_serial->available() && millis() - lastByteAt >= partialFrameTimeoutMs) parser.reset();
  return Frame::None;
}

void EasyNex::dispatch(Frame frame, bool deferTouch) {
  if (frame == Frame::Ready) {
    // The restarted display has no relationship to the previous page or touches.
    ++readyCount;
    lastCurrentPageId = currentPageId = -1;
    discardPendingTouches();
    pendingReply = availableReply = lateReply = Frame::None;
  } else if (frame == Frame::Page) {
    cancelNumberRead();
    ++pageCount; // A reload of the same page also resets its local components.
    lastCurrentPageId = currentPageId;
    currentPageId = parser.number();
  } else if (frame == Frame::Trigger) {
    const uint8_t id = parser.number();
    if (!deferTouch) {
      callTriggerFunction(id);
    } else if (pendingCount < touchCapacity) {
      // Some callbacks issue their own get. Hold them until no read is active.
      pending[(pendingHead + pendingCount) % touchCapacity] = {id, currentPageId};
      ++pendingCount;
    }
  } else if (lateReply != Frame::None && frame == lateReply) {
    // Consume only the expected reply type. Page and touch frames still run.
    lateReply = Frame::None;
  } else if (pendingReply != Frame::None && (frame == pendingReply || frame == Frame::Error)) {
    if (frame == Frame::Error) {
      drainLateReply(pendingReply, numberRequestedAt);
      finishRead(false);
    } else if (frame == Frame::Text) {
      const size_t length = strlen(parser.text());
      if (length < textCapacity) memcpy(textDestination, parser.text(), length + 1);
      finishRead(length < textCapacity);
    } else {
      numberResult = parser.number();
      finishRead(true);
    }
  }
}

void EasyNex::NextionListen() {
  expireNumberRead();
  if (pendingCount != 0) {
    const DeferredTouch event = pending[pendingHead];
    pendingHead = (pendingHead + 1) % touchCapacity;
    --pendingCount;
    if (event.page == currentPageId) callTriggerFunction(event.id);
    return;
  }
  // Poll without waiting for a header or remaining bytes. Leave subsequent
  // page or touch messages for the next poll so their order is preserved.
  unsigned remaining = listenBudget;
  while (remaining != 0) {
    const Frame frame = receive(remaining);
    if (frame == Frame::None) return;
    if (frame == Frame::Page || frame == Frame::Trigger || frame == Frame::Ready) {
      dispatch(frame, false);
      return;
    }
    // The deadline still applies if parsing a burst takes us past it.
    expireNumberRead();
    dispatch(frame, false);
  }
}

bool EasyNex::request(const String &component, Frame expected, uint32_t timeoutMs) {
  // Nextion get replies carry no request ID. Never overlap two requests.
  if (numberChannelBusy()) return false;
  unsigned remaining = requestDrainBudget;
  while (remaining != 0) {
    const Frame frame = receive(remaining);
    if (frame == Frame::None) break;
    // Discard replies already queued before this get, but preserve page and
    // touch events through the same parser used by NextionListen().
    dispatch(frame, true);
    if (frame == Frame::Ready) return false;
  }
  if (parser.partial() || _serial->available()) return false;

  writeStr("get " + component);
  const uint32_t start = millis();
  while (millis() - start < timeoutMs) {
    remaining = listenBudget;
    const Frame frame = receive(remaining);
    if (frame == expected) return true;
    if (frame == Frame::Error) return false;
    dispatch(frame, true);
    // A reply from the new session cannot complete the interrupted request.
    if (frame == Frame::Ready) return false;
  }
  // Allow the normal reply window to drain a delayed response even if this
  // caller used a shorter timeout. The caller does not wait for the drain.
  drainLateReply(expected, millis());
  return false;
}

bool EasyNex::startNumberRead(const char *component, uint32_t timeoutMs) {
  return startRead(component, Frame::Number, timeoutMs);
}

bool EasyNex::startTextRead(const char *component, char *destination, size_t capacity, uint32_t timeoutMs) {
  if (!destination || !capacity || !startRead(component, Frame::Text, timeoutMs)) return false;
  textDestination = destination;
  textCapacity = capacity;
  return true;
}

bool EasyNex::startRead(const char *component, Frame expected, uint32_t timeoutMs) {
  if (numberChannelBusy() || availableReply != Frame::None || parser.partial() || _serial->available()) return false;
  numberRequestedAt = millis();
  numberTimeoutMs = timeoutMs;
  pendingReply = expected;
  writeStr(String("get ") + component);
  return true;
}

void EasyNex::finishRead(bool ok) {
  availableReply = pendingReply;
  pendingReply = Frame::None;
  replyOk = ok;
}

void EasyNex::expireNumberRead() {
  const uint32_t elapsed = static_cast<uint32_t>(millis()) - numberRequestedAt;
  if (pendingReply != Frame::None && elapsed >= numberTimeoutMs) {
    drainLateReply(pendingReply, numberRequestedAt);
    finishRead(false);
  }
  if (lateReply != Frame::None &&
      static_cast<uint32_t>(millis()) - lateReplyStartedAt >= replyTimeoutMs) {
    lateReply = Frame::None;
  }
}

void EasyNex::drainLateReply(Frame expected, uint32_t startedAt) {
  lateReply = expected;
  lateReplyStartedAt = startedAt;
}

bool EasyNex::numberChannelBusy() {
  expireNumberRead();
  return pendingReply != Frame::None || lateReply != Frame::None;
}

bool EasyNex::takeNumberResult(uint32_t &value) {
  bool ok;
  if (!takeNumberResult(value, ok)) return false;
  if (!ok) value = UINT32_MAX;
  return true;
}

bool EasyNex::takeNumberResult(uint32_t &value, bool &ok) {
  expireNumberRead();
  if (availableReply != Frame::Number) return false;
  ok = replyOk;
  if (ok) value = numberResult;
  availableReply = Frame::None;
  return true;
}

bool EasyNex::takeTextResult(bool &ok) {
  expireNumberRead();
  if (availableReply != Frame::Text) return false;
  ok = replyOk;
  availableReply = Frame::None;
  return true;
}

void EasyNex::cancelNumberRead() {
  if (pendingReply != Frame::None) drainLateReply(pendingReply, numberRequestedAt);
  pendingReply = availableReply = Frame::None;
}

uint32_t EasyNex::readNumber(String component) {
  uint32_t value;
  return readNumber(component, value) ? value : UINT32_MAX;
}

bool EasyNex::readNumber(const String &component, uint32_t &value) {
  return readNumber(component, value, replyTimeoutMs);
}

bool EasyNex::readNumber(const String &component, uint32_t &value, uint32_t timeoutMs) {
  if (!request(component, Frame::Number, timeoutMs)) return false;
  value = parser.number();
  return true;
}

String EasyNex::readStr(String component) {
  return request(component, Frame::Text, replyTimeoutMs) ? String(parser.text()) : String("ERROR");
}

bool EasyNex::readStr(const String &component, char *destination, size_t capacity) {
  if (!destination || capacity == 0 || !request(component, Frame::Text, replyTimeoutMs)) return false;
  const size_t length = strlen(parser.text());
  if (length >= capacity) return false;
  memcpy(destination, parser.text(), length + 1);
  return true;
}
