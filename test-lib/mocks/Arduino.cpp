// Arduino compatibility stubs for native testing
#include "Arduino.h"

unsigned long millis() {
  return 0;
}

unsigned long micros() {
  return 0;
}

void delay(unsigned long ms) {
}

void delayMicroseconds(unsigned int us) {
}

void pinMode(uint8_t pin, uint8_t mode) {
}

void digitalWrite(uint8_t pin, uint8_t val) {
}

int digitalRead(uint8_t pin) {
  return 0;
}

int analogRead(uint8_t pin) {
  return 0;
}

void analogWrite(uint8_t pin, int val) {
}

void analogReference(uint8_t mode) {
}
