#pragma once
#include <Wire.h>
#include <VL53L1X.h>
#include "motion.h"

namespace rover {
bool imuRead(uint8_t addr,uint8_t reg,uint8_t *dst,size_t n) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) || Wire1.requestFrom(addr,n)!=n) return false;
  for (size_t i=0;i<n;i++) {
    int c=Wire1.read();
    if (c<0) return false;
    dst[i]=c;
  }
  return true;
}

bool imuWrite(uint8_t addr,uint8_t reg,uint8_t value) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg); Wire1.write(value);
  return Wire1.endTransmission()==0;
}

int identifyImu() {
  for (uint8_t addr:{0x68,0x69}) {
    uint8_t id;
    if (!imuRead(addr,0x75,&id,1) || id!=0x68 || !imuWrite(addr,0x6b,0x80)) continue;
    delay(200);
    const uint8_t config[][2]={{0x6b,1},{0x6c,0},{0x1a,5},{0x19,19},{0x1b,0},{0x1c,0}};
    for (auto &pair:config) {
      uint8_t actual;
      if (!imuWrite(addr,pair[0],pair[1])) return 0;
      if (pair[0]==0x6b) delay(100);
      if (!imuRead(addr,pair[0],&actual,1) || actual!=pair[1]) return 0;
    }
    delay(500);
    return addr;
  }
  return 0;
}

void imuLoop(void *) {
  if (!Wire1.begin(pins::imuSda,pins::imuScl,50000)) {vTaskDelete(nullptr);return;}
  Wire1.setTimeOut(40);
  int addr=0;
  for (;;) {
    if (!addr) addr=identifyImu();
    uint8_t raw[14];
    float values[7]{};
    bool valid=addr && imuRead(addr,0x3b,raw,sizeof(raw));
    if (valid) {
      for (int i=0;i<7;i++) {
        int16_t v=(raw[2*i]<<8)|raw[2*i+1];
        values[i]=i<3 ? v*9.80665f/16384 : i==3 ? v/340.f+36.53f : v*DEG_TO_RAD/131.f;
      }
    } else addr=0;
    portENTER_CRITICAL(&stateLock);
    live.imuValid=valid;
    if (valid) {
      memcpy(live.motion,values,sizeof(values));
      live.imuAt=millis();
    }
    portEXIT_CRITICAL(&stateLock);
    delay(valid?20:3000);
  }
}

void rangeLoop(void *) {
  if (!Wire.begin(pins::tofSda,pins::tofScl,100000)) {vTaskDelete(nullptr);return;}
  Wire.setTimeOut(40);
  for (;;) {
    VL53L1X sensor;
    sensor.setBus(&Wire);
    sensor.setTimeout(500);
    Wire.beginTransmission(pins::tofAddress);
    bool ready=Wire.endTransmission()==0 && sensor.init() &&
      sensor.setDistanceMode(VL53L1X::Long) && sensor.setMeasurementTimingBudget(50000);
    if (ready) sensor.startContinuous(100);
    uint32_t last=millis();
    while (ready && !sensor.last_status && millis()-last<500) {
      delay(10);
      if (!sensor.dataReady() || sensor.last_status) continue;
      unsigned mm=sensor.read(false);
      if (sensor.last_status || sensor.timeoutOccurred()) break;
      int status=sensor.ranging_data.range_status;
      last=millis();
      portENTER_CRITICAL(&stateLock);
      live.rangeValid=status==0 && mm>0 && mm<65535;
      live.rangeStatus=status;
      live.mm=mm;
      live.rangeAt=last;
      portEXIT_CRITICAL(&stateLock);
    }
    portENTER_CRITICAL(&stateLock);
    live.rangeValid=false;
    live.rangeStatus=-1;
    portEXIT_CRITICAL(&stateLock);
    delay(3000);
  }
}
}
