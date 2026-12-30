/* 09:32 15/03/2023 - change triggering comment */
#ifndef SYSTEM_STATE_H
#define SYSTEM_STATE_H

enum class OperationMode {
  BREW_AUTO = 0,
  BREW_MANUAL = 1,
  FLUSH = 2,
  DESCALE = 3,
  STEAM = 4,
  FLUSH_AUTO = 5,
};

struct SystemState {
  bool startupInitFinished = false;
  volatile bool heaterState;
  #if defined(PREDICTIVE_POWER) and !defined(HAVE_PID)
  bool preheatPhase;
  #endif
  #ifdef EXTRA_OPTIONS
  bool auxPumpAction = false;
  #endif
};

#endif
