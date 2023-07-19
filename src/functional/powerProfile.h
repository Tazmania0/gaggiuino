#ifndef POWERPROFILE_H
#define POWERPROFILE_H


#include "stdint.h"
#include "cmath"
#include "Arduino.h"
#define FLOWDATA 100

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
      case 6 ... 7:
        flowData[i] = 0;
        break;
      case 8 ... 15:
        flowData[i] = 15;
        break;
      case 16 ... 20:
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
    u_int32_t now = millis();
    if (now > putSampleTime)
    {
      if (putIndex < FLOWDATA) {
        flowData[putIndex++] = ceil(flow * 10);
        putSampleTime = now + flowSampleEvery;
      }

    }
  }
  float getFlow() {
    u_int32_t now = millis();
    if (now > getSampleTime)
    {
      putSampleTime = now + flowSampleEvery;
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
    putIndex = 0;
  }

  void brewStop() {
    for(putIndex; putIndex<FLOWDATA; putIndex++) flowData[putIndex]=0;
    putIndex=0;
    brewStartTime = 0;
    
  }
private:
  uint8_t flowData[FLOWDATA];
  uint32_t brewStartTime, putSampleTime, getSampleTime;
  const u_int16_t flowSampleEvery = 2000; //record flow rate every 2 seconds
  float delayData = 0;
  float flow;
  uint8_t putIndex = 0, getIndex = 0; //array indexe

};
#endif
