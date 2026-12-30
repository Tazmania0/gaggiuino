#include "EasyNextionLibrary.h"
#include <cassert>
#include <vector>

static uint32_t clockMs;
static std::vector<uint8_t> touches;
uint32_t millis() { return clockMs++; }
void delay(unsigned long ms) { clockMs += ms; }

// Stub the app's callbacks while testing the actual production receive path.
void EasyNex::callTriggerFunction(uint8_t triggerId) { touches.push_back(triggerId); }

static void checkBlockingTimeoutRecovery() {
  HardwareSerial serial;
  EasyNex display(serial);
  display.begin();
  uint32_t value = 42;
  char text[8] = "before";

  assert(!display.readNumber("old.val", value) && value == 42);
  assert(display.numberChannelBusy());
  assert(!display.readNumber("new.val", value));
  assert(!display.startNumberRead("h0.val", 100));
  assert(serial.sent == "get old.val\xFF\xFF\xFF");
  serial.rx = {'#', 2, 'P', 4, '#', 2, 'T', 5};
  display.NextionListen();
  display.NextionListen();
  assert(display.currentPageId == 4 && touches.back() == 5);
  assert(display.numberChannelBusy());
  serial.rx = {0x71, 8, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  display.NextionListen();
  assert(!display.takeNumberResult(value) && !display.numberChannelBusy());
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x71, 9, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  };
  assert(display.readNumber("new.val", value) && value == 9);

  serial.onPrint = nullptr;
  assert(!display.readStr("old.txt", text, sizeof(text)));
  assert(!display.readStr("new.txt", text, sizeof(text)) && std::string(text) == "before");
  assert(serial.sent == "get old.txt\xFF\xFF\xFF");
  serial.rx = {0x71, 9, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  display.NextionListen();
  assert(display.numberChannelBusy()); // A number cannot retire a late text reply.
  serial.rx = {0x70, 'o', 'l', 'd', 0xFF, 0xFF, 0xFF};
  display.NextionListen();
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70, 'n', 'e', 'w', 0xFF, 0xFF, 0xFF};
  };
  assert(display.readStr("new.txt", text, sizeof(text)) && std::string(text) == "new");

  serial.onPrint = nullptr;
  clockMs = UINT32_MAX - 600;
  assert(display.readNumber("missing.val") == UINT32_MAX);
  clockMs += 250; // Cross the clock rollover with the guard still active.
  assert(display.numberChannelBusy());
  clockMs += 150;
  assert(!display.numberChannelBusy());
  assert(display.readNumber("missing.val") == UINT32_MAX && display.numberChannelBusy());
  serial.rx = {0x88, 0xFF, 0xFF, 0xFF};
  display.NextionListen();
  assert(display.readyGeneration() == 1 && !display.numberChannelBusy());
}

int main() {
  using Frame = NextionFrameParser::Frame;
  HardwareSerial serial;
  EasyNex display(serial);
  display.begin();

  serial.rx = {'#', 2, 'P'};
  display.NextionListen();
  assert(display.currentPageId == 0);
  serial.rx = {7};
  display.NextionListen();
  assert(display.currentPageId == 7);

  serial.rx = {'#', 1, 'T', 9, '#', 2, 'T', 1};
  display.NextionListen();
  assert((touches == std::vector<uint8_t>{1}));
  serial.rx = {'#', 3, 'P', 4, 0x33, '#', 2, 'P', 8};
  display.NextionListen();
  assert(display.currentPageId == 8);

  serial.rx = {'#', 2, 'T'};
  display.NextionListen();
  clockMs += 30;
  display.NextionListen();
  serial.rx = {9};
  display.NextionListen();
  assert(touches.size() == 1);
  clockMs += 30;
  display.NextionListen();

  // A stale complete reply is drained before the new request. An
  // interleaved touch waits until the numeric request has returned.
  serial.rx = {0x71, 0, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {'#', 2, 'T', 3, 0x71, '#', 0xFF, 0xFF, 0x80, 0xFF, 0xFF, 0xFF};
  };
  assert(display.readNumber("value") == 0x80FFFF23u);
  assert(serial.sent == "get value\xFF\xFF\xFF");
  assert(touches.size() == 1);
  display.NextionListen();
  assert((touches == std::vector<uint8_t>{1, 3}));

  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x71, 0, 0, 0, 0, 0xFF, 0xFF}; // Missing terminator byte.
  };
  assert(display.readNumber("value") == UINT32_MAX);
  clockMs += 400;
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x71, 1, 0, 0, 0, 0xFF, 0, 0xFF}; // Non-consecutive terminator.
  };
  assert(display.readNumber("value") == UINT32_MAX);
  clockMs += 400;

  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70, 'A', 0xFF, 'B', 0xFF, 0xFF, 0xFF};
  };
  assert(display.readStr("label.txt") == "A\xFF" "B");
  char name[9] = "Original";
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70, 'E', 'R', 'R', 'O', 'R', 0xFF, 0xFF, 0xFF};
  };
  assert(display.readStr("label.txt", name, sizeof(name)) && std::string(name) == "ERROR");
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70, 'N', 'e', 'w', 0xFF, 0xFF}; // Partial text frame.
  };
  assert(!display.readStr("label.txt", name, sizeof(name)) && std::string(name) == "ERROR");
  clockMs += 400;
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70};
    for (size_t i = 0; i < NextionFrameParser::maxTextLength; ++i) port.rx.push_back('A');
    for (int i = 0; i < 3; ++i) port.rx.push_back(0xFF);
  };
  assert(!display.readStr("label.txt", name, sizeof(name)) && std::string(name) == "ERROR");
  assert(display.readStr("label.txt").size() == NextionFrameParser::maxTextLength);
  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {0x70};
    for (size_t i = 0; i <= NextionFrameParser::maxTextLength; ++i) port.rx.push_back('A');
    for (uint8_t byte : {'#', '\x02', 'T', '\x09'}) port.rx.push_back(byte);
    for (int i = 0; i < 3; ++i) port.rx.push_back(0xFF);
  };
  assert(display.readStr("label.txt") == "ERROR");
  assert(touches.size() == 2);
  clockMs += 400;

  serial.rx.assign(256, 0xAA);
  serial.rx.insert(serial.rx.end(), {'#', 2, 'T', 4});
  display.NextionListen();
  assert(serial.rx.size() == 228 && touches.size() == 2);
  for (int i = 0; i < 8; ++i) display.NextionListen();
  assert((touches == std::vector<uint8_t>{1, 3, 4}));

  serial.onPrint = [](HardwareSerial &port) {
    port.rx = {'#', 2, 'T', 9, 0x88, 0xFF, 0xFF, 0xFF, 0x71, 1, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  };
  assert(display.readNumber("value") == UINT32_MAX);
  assert(display.readyGeneration() == 1 && display.currentPageId == -1);
  display.NextionListen();
  assert((touches == std::vector<uint8_t>{1, 3, 4}));

  NextionFrameParser parser;
  Frame frame = Frame::None;
  const uint8_t coordinateEvent[] = {0x67, '#', 2, 'T', 9, 0, 0xFF, 0xFF, 0xFF};
  for (uint8_t byte : coordinateEvent) {
    frame = parser.consume(byte);
  }
  assert(frame == Frame::Other);

  HardwareSerial manualSerial;
  EasyNex manual(manualSerial);
  manual.begin();
  uint32_t slider = 0;
  assert(manual.startNumberRead("h0.val", 100));
  assert(manualSerial.sent == "get h0.val\xFF\xFF\xFF");
  assert(!manual.takeNumberResult(slider));
  assert(manual.readNumber("pId") == UINT32_MAX);
  assert(manualSerial.sent == "get h0.val\xFF\xFF\xFF");
  manualSerial.rx = {0x71, 130, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  manual.NextionListen();
  assert(manual.takeNumberResult(slider) && slider == 130);

  assert(manual.startNumberRead("h0.val", 100));
  clockMs += 100;
  assert(manual.takeNumberResult(slider) && slider == UINT32_MAX);
  assert(!manual.startNumberRead("h0.val", 100));
  manualSerial.rx = {0x71, 90, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  manual.NextionListen();
  assert(!manual.takeNumberResult(slider));
  assert(manual.startNumberRead("h0.val", 100));
  manual.cancelNumberRead();
  assert(!manual.startNumberRead("h0.val", 100));
  clockMs += 400;
  assert(manual.startNumberRead("h0.val", 100));
  manualSerial.rx = {'#', 2, 'P', 4, 0x71, 90, 0, 0, 0, 0xFF, 0xFF, 0xFF};
  manual.NextionListen();
  manual.NextionListen();
  assert(!manual.takeNumberResult(slider) && manual.currentPageId == 4);

  checkBlockingTimeoutRecovery();
}
