#ifndef POWERPROFILE_H
#define POWERPROFILE_H


#include "stdint.h"
#include "cmath"
#include "Arduino.h"
#define FLOWDATA 64

class PowerProfile {
public:
  PowerProfile() {
    for (uint8_t i = 0;i < FLOWDATA;i++)
    {
      switch (i)
      {
      case 0 ... 5:
        flowData[i] = 10;
        break;
      case 6 ... 8:
        flowData[i] = 0;
        break;
      case 9 ... 16:
        flowData[i] = 16;
        break;
      case 17 ... 22:
        flowData[i] = 12;
        break;
      default:
        break;
      }
    }
  }
  PowerProfile(float _delayData) : PowerProfile() {
    delayData = _delayData > 0 ? _delayData : -_delayData;
  }

  void update(float flow) {
    uint32_t now = millis();
    if (now > putSampleTime)
    {
      if (putIndex < FLOWDATA) {
        flowData[putIndex++] = ceil(flow * 10);
        putSampleTime = now + flowSampleEvery;
      }

    }
  }
  float getFlow() {
    uint32_t now = millis();
    if (now > getSampleTime)
    {
      getSampleTime = now + flowSampleEvery;
      return flow = getIndex < FLOWDATA ? (float)flowData[getIndex++] / 10.0f : 0.0f;
    }
    else
    {
      return flow;
    }
  }


  void resetIndex() {
    putIndex = 0;
    getIndex = 0;
  }

  void brewStart() {
    brewStartTime = millis();
    putSampleTime = brewStartTime + flowSampleEvery;
    putIndex = 0; // reset only put index, ready to record actual flow
  }

  void brewStop() {
    for(; putIndex<FLOWDATA; putIndex++) flowData[putIndex]=0;
    getIndex=0; // reset get index, ready for next shot
    brewStartTime = 0;
    
  }
private:
  uint8_t flowData[FLOWDATA];
  uint32_t brewStartTime, putSampleTime, getSampleTime;
  const uint16_t flowSampleEvery = 2000; //record flow rate every 2 seconds
  float delayData = 0;
  float flow;
  uint8_t putIndex = 0, getIndex = 0; //array indexe

};
#endif
