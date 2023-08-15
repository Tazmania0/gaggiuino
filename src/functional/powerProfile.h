#ifndef POWERPROFILE_H
#define POWERPROFILE_H


#include "stdint.h"
#include "cmath"
#include "Arduino.h"
//#include <FlashStorage_STM32.h>

#define FLOWDATA 64
#ifndef HAVE_GAGGIA_V2
#define HEATING_CAPACITY 35u //1200W heater 340W for every ml/s heated form 20 to 100 degree  
#else
#define HEATING_CAPACITY 27u //900W heater 340W for every ml/s heated form 20 to 100 degree
#endif
class PowerProfile {
public:
  PowerProfile() {
   /*
    for (uint8_t i = 0;i < FLOWDATA;i++)
    {
      switch (i)
      {
      case 0 ... 5:
        flowData[i] = 10;
        break;
      case 6 ... 11:
        flowData[i] = 1;
        break;
      case 12 ... 15:
        flowData[i] = 15;
        break;
      case 16 ... 19:
        flowData[i] = 18;
        break;
      case 20 ... 24:
        flowData[i] = 12;
        break;  
      default:
        break;
      }
    }
    */

   //SPI flash initialize
   }

  PowerProfile(float _delayData) : PowerProfile() {
    delayData = _delayData > 0 ? _delayData : -_delayData;
  }

  
  void loadData()
  { //  uint8_t buf[256];
 //     EEPROM.put(2048,flowData);
 //     EEPROM.get(2048,flowData);
  //    int i = 15; 
  }
  void update(float flow) {
    uint32_t now = millis();
    uint8_t oldFlow = flowData[putIndex]>>2;
    
    if (now > putSampleTime)
    {
      if (putIndex < FLOWDATA) {
        //flowData[putIndex++] = ceil(flow * 10);
        //moving average of 4 values AverageValue* = AverageValue* + NewData - AverageValue*/4
        //AverageValue = AverageValue*/4
        uint8_t newFlow = min(static_cast<unsigned int>(ceil(flow * 10)),HEATING_CAPACITY);
        flowError = flowError + newFlow - oldFlow; 
        flowData[putIndex] = flowData[putIndex] + newFlow - oldFlow;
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
      return flow = getIndex < FLOWDATA ? (float)flowData[getIndex++] / (4*10.0f) : 0.0f;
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
  
    
  }

  void brewStop() {
    //avoid temperature drop at end of the shot
    
    if(putIndex<FLOWDATA)
    {
      flowData[putIndex+1]=flowData[putIndex];
      putIndex++;
    }
    for(; putIndex<FLOWDATA; putIndex++) {
            flowData[putIndex] = flowData[putIndex] - (flowData[putIndex]>>2); //!!!optimize for flow 0
              flowError = flowError + flowData[putIndex];

    } 
    
    getIndex=0; // reset get index, ready for next shot
    brewStartTime = 0;
    volume = 0;
    flow = 0;
    for (uint8_t i=0; i<FLOWDATA; volume += flowData[i++]);
    lastFlowError = (100*abs(flowError))/volume;    
  }
uint8_t getflowError()
{
  return lastFlowError;
}  

uint8_t* getBuffer()
{
  return flowData;
}
private:
  uint8_t flowData[FLOWDATA]; // =  {4*9 , 4* 11 , 4* 10, 4*10,4* 10, 4* 3, 4* 1,4* 1, 4*1 ,4*1, 4*5, 4*14 , 4*22,4* 9, 4*2, 4*21,4*23, 4*21, 4*18, 4*17, 4*13, 4*12, 4*10, 4* 10, 4*10};
  uint32_t brewStartTime, putSampleTime, getSampleTime;
  const uint16_t flowSampleEvery = 2000; //record flow rate every 2 seconds
  float delayData = 0;
  float flow;
  uint8_t putIndex = 0, getIndex = 0; //array indexes
  uint8_t AvgCnt = 4;
  int16_t flowError = 0;
  uint8_t lastFlowError = 0;
  uint16_t volume = 0;

};
#endif
