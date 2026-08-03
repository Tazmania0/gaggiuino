#ifndef Arduino_h
#define Arduino_h

#include <cstdint>
#include <cstdlib>
#include <string>

// Minimal Arduino compatibility for native testing

// String type
using String = std::string;

// Arduino types
using byte = unsigned char;

// Time functions
unsigned long millis();
unsigned long micros();
void delay(unsigned long ms);
void delayMicroseconds(unsigned int us);

// Pin modes and digital I/O
#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);

// Analog I/O
int analogRead(uint8_t pin);
void analogWrite(uint8_t pin, int val);
void analogReference(uint8_t mode);

// Serial communication
void Serial_begin(unsigned long);
void Serial_print(const char*);
void Serial_println(const char*);

#endif // Arduino_h
