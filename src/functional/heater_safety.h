#ifndef HEATER_SAFETY_H
#define HEATER_SAFETY_H

#include <stdint.h>
#include <string.h>

inline bool validTemperatureEncoding(float raw) {
  // The firmware builds with Ofast, which permits assuming floating-point
  // inputs are finite. Test the IEEE-754 exponent as integer bits instead.
  uint32_t bits;
  static_assert(sizeof(bits) == sizeof(raw), "Expected binary32 temperature");
  memcpy(&bits, &raw, sizeof(bits));
  return (bits & 0x7f800000u) != 0x7f800000u;
}

inline bool heaterPwmState(bool wasOn, uint32_t elapsed, uint16_t on, uint16_t off) {
  // Zero duty has priority even if the configured period is also zero.
  if (on == 0) return false;
  if (off == 0) return true;
  return wasOn ? elapsed < on : elapsed >= off;
}

inline bool boilerFillPressureSettled(float baseline, float previous, float current,
                                      float maxRise, float maxFall) {
  // A transient spike followed by a return to baseline is not evidence that
  // the pump filled the boiler. Require the settling sample to remain elevated.
  const float change = current - previous;
  return current - baseline > maxRise && change < maxRise && change > -maxFall;
}

#endif
