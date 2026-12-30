#include "NextionFrameParser.h"

void NextionFrameParser::reset() {
  state = State::Header;
  ffCount = 0;
}

void NextionFrameParser::start(uint8_t byte) {
  switch (byte) {
    case '#':
      state = State::CustomLength;
      return;
    case 0x70:
      textLength = 0;
      textInvalid = false;
      state = State::Text;
      return;
    case 0x71:
      value = 0;
      remaining = 4;
      result = Frame::Number;
      state = State::Payload;
      return;
    case 0x00:
      // 00 FF FF FF is an error; 00 00 00 FF FF FF is startup.
      state = State::ZeroStatus;
      return;
    case 0x65:
    case 0x66:
    case 0x67:
    case 0x68:
      // Consume native event payloads so their bytes cannot start custom frames.
      remaining = byte == 0x65 ? 3 : (byte == 0x66 ? 1 : 5);
      result = Frame::Other;
      state = State::Payload;
      return;
    case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x09:
    case 0x11: case 0x12: case 0x1A: case 0x1B: case 0x1C: case 0x1D:
    case 0x1E: case 0x1F: case 0x20: case 0x24:
      result = Frame::Error;
      state = State::Terminator;
      return;
    case 0x88:
      result = Frame::Ready;
      state = State::Terminator;
      return;
    case 0x01: case 0x86: case 0x87: case 0x89: case 0xFD: case 0xFE:
      result = Frame::Other;
      state = State::Terminator;
      return;
    default:
      return;
  }
}

void NextionFrameParser::appendText(uint8_t byte) {
  if (textLength == maxTextLength || byte == 0) textInvalid = true;
  if (!textInvalid) textBuffer[textLength++] = static_cast<char>(byte);
}

NextionFrameParser::Frame NextionFrameParser::consume(uint8_t byte) {
  switch (state) {
    case State::Header:
      start(byte);
      break;
    case State::CustomLength:
      // 0x23 is also a native error code when followed by FF FF FF.
      if (byte == 0xFF) {
        result = Frame::Error;
        ffCount = 1;
        state = State::Terminator;
      } else if (byte == 2) {
        state = State::CustomGroup;
      } else if (byte == 0) {
        reset();
      } else {
        // A malformed length must never reach the page or trigger dispatcher.
        remaining = byte;
        state = State::DiscardCustom;
      }
      break;
    case State::CustomGroup:
      if (byte == 'P' || byte == 'T') {
        result = byte == 'P' ? Frame::Page : Frame::Trigger;
        state = State::CustomId;
      } else {
        remaining = 1;
        state = State::DiscardCustom;
      }
      break;
    case State::CustomId:
      value = byte;
      reset();
      return result;
    case State::DiscardCustom:
      if (--remaining == 0) reset();
      break;
    case State::ZeroStatus:
      if (byte == 0) {
        remaining = 1;
        result = Frame::Other;
        state = State::Payload;
      } else if (byte == 0xFF) {
        result = Frame::Error;
        ffCount = 1;
        state = State::Terminator;
      } else {
        reset();
        start(byte);
      }
      break;
    case State::Payload:
      // The four numeric payload bytes are little-endian and may contain
      // any byte, including the custom start marker or three consecutive FFs.
      if (result == Frame::Number) value |= uint32_t(byte) << (8 * (4 - remaining));
      if (--remaining == 0) state = State::Terminator;
      break;
    case State::Terminator:
      if (byte != 0xFF) {
        reset();
        start(byte);
      } else if (++ffCount == 3) {
        reset();
        return result;
      }
      break;
    case State::Text:
      if (byte == 0xFF) {
        if (++ffCount == 3) {
          textBuffer[textLength] = '\0';
          reset();
          return textInvalid ? Frame::None : Frame::Text;
        }
      } else {
        // An isolated FF belongs to the text. Drain oversized replies to
        // their terminator without treating their contents as touch events.
        while (ffCount != 0) {
          appendText(0xFF);
          --ffCount;
        }
        appendText(byte);
      }
      break;
  }
  return Frame::None;
}
