/*!
 * callTriggers.cpp - Easy library for Nextion Displays
 * Copyright (c) 2020 Athanasios Seitanis < seithagta@gmail.com >.
 * All rights reserved under the library's licence
 */

#include "EasyNextionLibrary.h"
#include "trigger.h"

void EasyNex::callTriggerFunction(uint8_t triggerId) {
  using Handler = void (*)();
  static const Handler handlers[] = {
    trigger0, trigger1, trigger2, trigger3, trigger4, trigger5, trigger6, trigger7,
    trigger8, trigger9, trigger10, trigger11, trigger12, trigger13, trigger14, trigger15,
    trigger16, trigger17, trigger18, trigger19, trigger20, trigger21, trigger22, trigger23,
    trigger24, trigger25, trigger26, trigger27, trigger28, trigger29, trigger30, trigger31,
    trigger32, trigger33, trigger34, trigger35, trigger36, trigger37, trigger38, trigger39,
    trigger40, trigger41, trigger42, trigger43, trigger44, trigger45, trigger46, trigger47,
    trigger48, trigger49, trigger50,
  };
  // Unimplemented weak callbacks resolve to null. Ignore those IDs.
  if (triggerId < sizeof(handlers) / sizeof(handlers[0]) && handlers[triggerId]) {
    handlers[triggerId]();
  }
}
