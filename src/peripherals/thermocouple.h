/* 09:32 15/03/2023 - change triggering comment */
#ifndef THERMOCOUPLE_H
#define THERMOCOUPLE_H

#include "pindef.h"

#if defined SINGLE_BOARD
#include <Adafruit_MAX31855.h>
SPIClass thermoSPI(thermoDI, thermoDO, thermoCLK);
Adafruit_MAX31855 thermocouple(thermoCS, &thermoSPI);
#else
#ifndef USE_FLASH
#include <max6675.h>
SPIClass thermoSPI(thermoDI, thermoDO, thermoCLK);
MAX6675 thermocouple(thermoCS, &thermoSPI);
#else
#define MAX6675_SPI_SPEED 1000000
#include <GyverMAX6675_SPI.h>
GyverMAX6675_SPI<thermoCS> thermocouple;
#endif
#endif

static inline void thermocoupleInit(void) {
  #ifndef USE_FLASH
  thermocouple.begin();
  #endif
}

static inline float thermocoupleRead(void) {
  #ifndef USE_FLASH
   return thermocouple.readCelsius();
  #else
  return thermocouple.getTemp();
  #endif
}

#endif
