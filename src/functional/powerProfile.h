#ifndef POWERPROFILE_H
#define POWERPROFILE_H


#include "stdint.h"
#include "cmath"
#include "Arduino.h"
#if __has_include("eeprom_data/eeprom_data.h")
#include "eeprom_data/eeprom_data.h"
#endif
#ifndef MAX_PROFILES
#define MAX_PROFILES 5
#endif

#ifndef FLOWDATA
#define FLOWDATA 64
#endif

//power to heat 1ml 
#define POWER_MW_ML 34000U

typedef uint8_t FlowData[MAX_PROFILES][FLOWDATA];
class PowerProfile {
public:
  PowerProfile() {

  }

  void flowCapacity(uint16_t _power) {

    heatingCapacity = _power / powerml;
    heatingCapacity = heatingCapacity > 62 ? 62 : heatingCapacity; //avoid overflow of flow array

  }
  //every flow data is computed averaging last 4 shots 
  void update(float flow) {
    uint32_t now = millis();
    uint8_t oldFlow = flowData[putIndex] >> 2;
    if (now > putSampleTime)
    {
      if (putIndex < FLOWDATA) {
        //flowData[putIndex++] = ceil(flow * 10);
        //moving average of 4 values AverageValue* = AverageValue* + NewData - AverageValue*/4
        //AverageValue = AverageValue*/4
        //Fast calculation of moving average prevent byte value overflow
        uint8_t newFlow = min(static_cast<unsigned int>(ceil(flow * 10)), static_cast<unsigned int>(heatingCapacity));
        flowError = flowError + newFlow - oldFlow;
        flowData[putIndex] = flowData[putIndex] + newFlow - oldFlow;
        putIndex++;
        putSampleTime = now + flowSampleEvery;
      }

    }
  }
 //every flow data is computed averaging last 4 shots 
  void update(float flow, FlowData* _flowData, uint8_t activeProfile) {

    if ((_flowData == NULL) || (activeProfile > (MAX_PROFILES - 1))) return;
    uint32_t now = millis();
    if (now > putSampleTime)
    {
      if (putIndex < FLOWDATA) {
        //flowData[putIndex++] = ceil(flow * 10);
        //moving average of 4 values AverageValue* = AverageValue* + NewData - AverageValue*/4
        //AverageValue = AverageValue*/4
        //Fast calculation of moving average prevent byte value overflow
        uint8_t oldFlow = (*_flowData)[activeProfile][putIndex] >> 2;
        uint16_t newFlow = min(static_cast<unsigned int>(ceil(flow * 10)), static_cast<unsigned int>(heatingCapacity));
        flowError = flowError + newFlow - oldFlow;
        (*_flowData)[activeProfile][putIndex] = constrain((uint16_t)(((*_flowData)[activeProfile][putIndex] - oldFlow)) + newFlow, 0u, 255U);
        putIndex++;
        putSampleTime = now + flowSampleEvery;
      }

    }
  }

  float getFlow() {
    uint32_t now = millis();
    if (now > getSampleTime)
    {
      getSampleTime = now + flowSampleEvery;
      return flow = getIndex < FLOWDATA ? (float)flowData[getIndex++] / (4 * 10.0f) : 0.0f;
    }
    else
    {
      return flow;
    }
  }

  float getFlow(const FlowData* _flowData, uint8_t activeProfile) {
    if ((_flowData == NULL) || (activeProfile > (MAX_PROFILES - 1))) return flow = 0;
    uint32_t now = millis();
    if (now > getSampleTime)
    {
      getSampleTime = now + flowSampleEvery;
      return flow = getIndex < FLOWDATA ? (float)(*_flowData)[activeProfile][getIndex++] / (4 * 10.0f) : 0.0f;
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
    //putSampleTime = brewStartTime + flowSampleEvery;
    putSampleTime = brewStartTime;
    putIndex = 0; // reset only put index, ready to record actual flow
    flowError = 0;
    _lastFlowError = false;
  }

  void brewStop(FlowData* _flowData, uint8_t activeProfile) {
    if ((_flowData == NULL) || (activeProfile > (MAX_PROFILES - 1))) return;

    // StopIndex = putIndex < FLOWDATA ? putIndex : StopIndex;
    //avoid temperature drop at end of the shot
    if ((putIndex > 2) && (putIndex < FLOWDATA))
    {
      (*_flowData)[activeProfile][putIndex - 1] = (*_flowData)[activeProfile][putIndex - 2];
      (*_flowData)[activeProfile][putIndex] = (*_flowData)[activeProfile][putIndex - 1];

      putIndex++;
    }
    for (; putIndex < FLOWDATA; putIndex++) {
      (*_flowData)[activeProfile][putIndex] = (*_flowData)[activeProfile][putIndex] > 3 ? (*_flowData)[activeProfile][putIndex] - ((*_flowData)[activeProfile][putIndex] >> 2) : 0; //!!!optimize for flow 0
      flowError = flowError + (*_flowData)[activeProfile][putIndex];

    }
    if (!_lastFlowError) //do not compute flow error more then once
    {
      for (uint8_t i = 0; i < FLOWDATA; volume += (*_flowData)[activeProfile][i++]);
      // An empty trace has no reference volume for a relative error.
      lastFlowError = volume == 0 ? 0 : (100 * abs(flowError)) / volume;
    }
    getIndex = 0; // reset get index, ready for next shot
    brewStartTime = 0;
    volume = 0;
    flow = 0;

  }

  void brewStop() {

    //avoid temperature drop at end of the shot
    if ((putIndex > 2) && (putIndex < FLOWDATA))
    {
      flowData[putIndex - 1] = flowData[putIndex - 2];
      flowData[putIndex] = flowData[putIndex - 1];
      putIndex++;
    }
    for (; putIndex < FLOWDATA; putIndex++) {
      flowData[putIndex] = flowData[putIndex] > 3 ? flowData[putIndex] - (flowData[putIndex] >> 2) : 0; //!!!optimize for flow 0
      flowError = flowError + flowData[putIndex];

    }

    if (!_lastFlowError) //do not compute flow error more then once
    {
      for (uint8_t i = 0; i < FLOWDATA; volume += flowData[i++]);
      // An empty trace has no reference volume for a relative error.
      lastFlowError = volume == 0 ? 0 : (100 * abs(flowError)) / volume;
    }
    getIndex = 0; // reset get index, ready for next shot
    brewStartTime = 0;
    volume = 0;
    flow = 0;

  }

  uint8_t getflowError() {
    uint8_t result = lastFlowError;
    _lastFlowError = true;
    lastFlowError = 0;
    return result;
  }

  uint8_t* getBuffer() {
    return flowData;
  }
private:
  uint8_t flowData[FLOWDATA]; // =  {4*9 , 4* 11 , 4* 10, 4*10,4* 10, 4* 3, 4* 1,4* 1, 4*1 ,4*1, 4*5, 4*14 , 4*22,4* 9, 4*2, 4*21,4*23, 4*21, 4*18, 4*17, 4*13, 4*12, 4*10, 4* 10, 4*10};
  uint32_t brewStartTime, putSampleTime, getSampleTime;
  const uint16_t flowSampleEvery = 2000; //record flow rate every 2 seconds
  float delayData = 0;
  float flow;
  uint8_t putIndex = 0, getIndex = 0; //array indexes
  int16_t flowError = 0;
  uint8_t lastFlowError = 0;
  uint16_t volume = 0;
  const uint16_t powerml = 34; 
  uint8_t heatingCapacity = 27; // maximum flow that can be heated by heater of Gaggia v2 900W, to brew temperture
  bool _lastFlowError = false;

};
#endif
