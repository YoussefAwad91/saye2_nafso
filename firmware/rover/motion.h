#pragma once
#include <Arduino.h>
#include "pins.h"
#include "control.h"
#include "soc/gpio_reg.h"

namespace rover {
// Both were the other way round: on the floor the counts fell when the car drove forward (24 Dec 2026).
constexpr int encoderForward[2]={1,-1};
constexpr float countsPerTurn=454.0f;
// User correction: D1 and D3 drive the rover forward, D0 and D2 backward.
constexpr int forwardIndex[2]={1,3};
struct Counter {
  int64_t count=0;
  uint32_t invalid=0;
  unsigned ab=0;
};
struct Readings {
  int64_t counts[2]{};
  uint32_t invalid[2]{}, wheelsAt=0, imuAt=0, rangeAt=0;
  float rpm[2]{}, motion[7]{};
  int actual[2]{}, mm=0, rangeStatus=-1;
  bool imuValid=false, rangeValid=false;
};
portMUX_TYPE stateLock=portMUX_INITIALIZER_UNLOCKED;
Drive drive;
Readings live;
Counter encoder[2];
Wheel wheel[2];
Holder holder[2];

inline unsigned IRAM_ATTR readAB(int i) {
  // All four fixed inputs are on the same 32..39 input register.
  unsigned levels=REG_READ(GPIO_IN1_REG);
  return (levels>>(i==0?2:0))&3u;
}
void IRAM_ATTR countEdge(void *arg) {
  int i=(intptr_t)arg;
  portENTER_CRITICAL_ISR(&stateLock);
  unsigned ab=readAB(i);
  unsigned prev=encoder[i].ab;
  if ((prev^ab)==3) ++encoder[i].invalid;
  else if (prev!=ab) encoder[i].count+=((prev>>1)^(ab&1))?1:-1;
  encoder[i].ab=ab;
  portEXIT_CRITICAL_ISR(&stateLock);
}

bool requestControl(int src,const char *cmd) {
  portENTER_CRITICAL(&stateLock);
  bool ok=drive.command(src,cmd,millis());
  portEXIT_CRITICAL(&stateLock);
  return ok;
}

bool writeWheel(int i,int value) {
  int f=pins::motor[forwardIndex[i]], b=pins::motor[forwardIndex[i]^1];
  if (!value) {
    bool a=ledcWrite(f,0);
    bool c=ledcWrite(b,0);
    return a && c;
  }
  return ledcWrite(value>0?b:f,0) && ledcWrite(value>0?f:b,ledDuty(value));
}

void controlLoop(void *) {
  TickType_t wake=xTaskGetTickCount();
  uint32_t prev=millis(),window=prev;
  int64_t base[2]{};
  int written[2]{};
  uint32_t seen=0;
  for (;;) {
    portENTER_CRITICAL(&stateLock);
    uint32_t now=millis();
    drive.expire(now);
    if (drive.owner && now-prev>35) drive.stop("Control deadline");
    prev=now;
    if (seen!=drive.epoch) {
      for (auto &w:wheel) { w.applied=0;w.offSince=now; }
      seen=drive.epoch;
    }
    bool update=now-window>=100;
    for (int i=0;i<2;i++) {
      int64_t count=encoder[i].count*encoderForward[i];
      live.counts[i]=count;
      live.invalid[i]=encoder[i].invalid;
      // Skipped edges are reported, not a reason to stop. A dead encoder still trips the stall check.
      if (update) {
        live.rpm[i]=60000.0f*(count-base[i])/(countsPerTurn*(now-window));
        base[i]=count;
      }
      // The holder also runs while DRIVE gives percent, so its last 20 ms of counts are always right.
      int held=holder[i].percent(drive.bySpeed?drive.target[i]:0,count,drive.gains[i]);
      if (!wheel[i].tick(drive.bySpeed?held:drive.target[i],count,now))
        drive.stop(i?"Right wheel not turning":"Left wheel not turning");
    }
    if (update) window=now;
    live.wheelsAt=now;
    int desired[2]={drive.owner?wheel[0].applied:0,drive.owner?wheel[1].applied:0};
    portEXIT_CRITICAL(&stateLock);

    bool ok=true;
    for (int i=0;i<2;i++) {
      if (written[i]==desired[i]) continue;
      if (!writeWheel(i,desired[i])) {ok=false;break;}
      written[i]=desired[i];
    }
    if (!ok) {
      for (int pin:pins::motor) {
        ledcWrite(pin,0);
        ledcDetach(pin);
        pinMode(pin,OUTPUT);
        digitalWrite(pin,LOW);
      }
      written[0]=written[1]=0;
    }
    portENTER_CRITICAL(&stateLock);
    if (!ok) {drive.outputOK=false;drive.stop("PWM failure");}
    for (int i=0;i<2;i++) live.actual[i]=written[i];
    portEXIT_CRITICAL(&stateLock);
    vTaskDelayUntil(&wake,pdMS_TO_TICKS(5));
  }
}

bool startMotion() {
  for (int pin:pins::motor) {pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
  for (int pin:pins::motor)
    if (!ledcAttach(pin,500,12) || !ledcWrite(pin,0)) return false;
  for (int i=0;i<2;i++) {
    pinMode(pins::a[i],INPUT);pinMode(pins::b[i],INPUT);
    encoder[i].ab=readAB(i);
    for (int pin:{pins::a[i],pins::b[i]})
      attachInterruptArg(pin,countEdge,(void*)(intptr_t)i,CHANGE);
  }
  return xTaskCreatePinnedToCore(controlLoop,"drive",4096,nullptr,6,nullptr,1)==pdPASS;
}
}
