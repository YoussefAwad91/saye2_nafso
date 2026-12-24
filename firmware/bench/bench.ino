#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <esp_random.h>
#include <driver/rmt_tx.h>
#include "pins.h"
#include "settings.h"
#include "logic.h"

Encoder wheels[2];
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Line line;
Pulse pulse;
VL53L1X laser;
bool enc=false, ranging=false, armed=false, fault=false, pwm=false;
uint8_t imu=0;
uint32_t stopped=0, armTime=0, rangeTime=0, seq=0, errors=0;
char token[10];
enum View { MENU, COUNTS, DISTANCE, MOTION, LEFT_TRIAL, RIGHT_TRIAL, RAW };
View view=MENU;
Encoder baseline[2];
uint32_t displayed=0;
bool busReady=false, imuBusReady=false;

unsigned IRAM_ATTR stateAB(int i) {
  return (digitalRead(pins::a[i])<<1) | digitalRead(pins::b[i]);
}

void IRAM_ATTR edge(void *arg) {
  int i=(intptr_t)arg;
  portENTER_CRITICAL_ISR(&lock);
  wheels[i].update(stateAB(i));
  portEXIT_CRITICAL_ISR(&lock);
}

void encoders() {
  if (enc) return;
  for (int i=0;i<2;i++) {
    pinMode(pins::a[i],INPUT);
    pinMode(pins::b[i],INPUT);
    wheels[i].ab=stateAB(i);
    for (int pin : {pins::a[i],pins::b[i]})
      attachInterruptArg(pin,edge,(void*)(intptr_t)i,CHANGE);
  }
  enc=true;
}

bool probe(TwoWire &bus,int addr) {
  bus.beginTransmission(addr);
  return bus.endTransmission()==0;
}

bool problem(const char *reason) {
  if (view!=RAW) Serial.println(reason);
  return false;
}

bool openBus(bool motion) {
  TwoWire &bus=motion ? Wire1 : Wire;
  bool &ready=motion ? imuBusReady : busReady;
  if (ready) return true;
  int sda=motion ? pins::imuSda : pins::tofSda;
  int scl=motion ? pins::imuScl : pins::tofScl;
  if (!bus.begin(sda,scl,motion ? 50000 : 100000)) return problem("ESP32 could not start this I2C bus.");
  bus.setTimeOut(50);
  delay(10);
  ready=true;
  return true;
}

bool inspectBus(bool motion) {
  TwoWire &bus=motion ? Wire1 : Wire;
  int sda=motion ? pins::imuSda : pins::tofSda;
  int scl=motion ? pins::imuScl : pins::tofScl;
  Serial.printf("\n%s   SDA %d / SCL %d   expected %s\n",
    motion?"IMU":"Distance",sda,scl,motion?"0x68 or 0x69":"0x29");
  if (!openBus(motion)) return false;
  delay(2);
  int data=digitalRead(sda), clockLevel=digitalRead(scl);
  if (!data || !clockLevel) {
    Serial.printf("GPIO sample: SDA %s, SCL %s. Checking sensor directly.\n",
                  data?"high":"LOW",clockLevel?"high":"LOW");
    return true; // Skip the broad scan, but still try the expected device.
  }
  int found=0;
  for (int addr=8;addr<120;addr++) {
    bus.beginTransmission(addr);
    int err=bus.endTransmission();
    if (!err) {
      Serial.printf("Device answered at 0x%02X\n",addr);
      ++found;
    } else if (err!=2) {
      Serial.printf("Bus error %d at 0x%02X. Scan stopped.\n",err,addr);
      return false;
    }
  }
  if (!found) Serial.println("No device answered on this pin pair.");
  return found>0;
}

bool readRegs(int addr,int reg,uint8_t *buf,size_t n) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  if (Wire1.endTransmission(false) || Wire1.requestFrom((uint8_t)addr,n)!=n) return false;
  for (size_t i=0;i<n;i++) {
    int value=Wire1.read();
    if (value<0) return false;
    buf[i]=value;
  }
  return true;
}

bool setReg(int addr,int reg,int value) {
  Wire1.beginTransmission(addr);
  Wire1.write(reg);
  Wire1.write(value);
  uint8_t back;
  if (Wire1.endTransmission()) return problem("IMU register write failed.");
  if (reg==0x6b) delay(100);
  if (!readRegs(addr,reg,&back,1)) return problem("IMU register readback failed.");
  if (back!=value && view!=RAW)
    Serial.printf("IMU register 0x%02X returned 0x%02X instead of 0x%02X.\n",reg,back,value);
  return back==value;
}

bool startImu() {
  if (imu) return true;
  if (!openBus(true)) return false;
  bool answered=false;
  for (int addr : {0x68,0x69}) {
    uint8_t id;
    if (!readRegs(addr,0x75,&id,1)) {
      if (view!=RAW) Serial.printf("Could not read IMU identity at 0x%02X.\n",addr);
      continue;
    }
    answered=true;
    if (view!=RAW) Serial.printf("IMU at 0x%02X reports ID 0x%02X (expected 0x68).\n",addr,id);
    if (view==RAW) Serial.printf("ID,%02x,%02x\n",addr,id);
    if (id!=0x68) continue;
    Wire1.beginTransmission(addr);
    Wire1.write(0x6b);
    Wire1.write(0x80);
    if (Wire1.endTransmission()) return problem("MPU6050 reset failed.");
    delay(200);
    if (!setReg(addr,0x6b,1) || !setReg(addr,0x6c,0) ||
        !setReg(addr,0x1a,5) || !setReg(addr,0x19,19) ||
        !setReg(addr,0x1b,0) || !setReg(addr,0x1c,0)) return false;
    delay(500);
    imu=addr;
    if (view!=RAW) Serial.println("MPU6050 configuration verified.");
    return true;
  }
  if (!answered) problem("No IMU identity received. Try the standalone imu_check sketch.");
  return false;
}

bool readImuValues(float *values) {
  uint8_t raw[14];
  if (!readRegs(imu,0x3b,raw,sizeof(raw))) return false;
  for (int i=0;i<14;i+=2) {
    int16_t v=(raw[i]<<8)|raw[i+1];
    float value=i<6 ? v*9.80665f/16384 : i==6 ? v/340.f+36.53f : v*DEG_TO_RAD/131.f;
    values[i/2]=value;
  }
  return true;
}

void stationaryCheck() {
  view=MENU;
  if (!startImu()) return;
  Serial.println("Keep the sensor still...");
  float sum[7]={}, low[7]={}, high[7]={};
  int valid=0;
  constexpr int attempts=20;
  for (int i=0;i<attempts;i++) {
    delay(20);
    float v[7];
    if (!readImuValues(v)) { ++errors; continue; }
    for (int j=0;j<7;j++) {
      if (j>=4) v[j]*=RAD_TO_DEG;
      sum[j]+=v[j];
      if (!valid || v[j]<low[j]) low[j]=v[j];
      if (!valid || v[j]>high[j]) high[j]=v[j];
    }
    ++valid;
  }
  Serial.printf("Valid reads %d/%d | I2C errors %d\n",valid,attempts,attempts-valid);
  if (!valid) {
    imu=0;
    Serial.println("No readings. Send 6 to check connections.");
    return;
  }
  for (float &v:sum) v/=valid;
  float gravity=sqrtf(sum[0]*sum[0]+sum[1]*sum[1]+sum[2]*sum[2]);
  Serial.printf("Gravity magnitude %.2f m/s^2 (expect about 9.81 at rest)\n",gravity);
  for (int j:{0,4}) {
    Serial.printf("%s mean X/Y/Z   %.2f  %.2f  %.2f\n",j?"Gyro (deg/s)":"Accel (m/s^2)",sum[j],sum[j+1],sum[j+2]);
    Serial.printf("Peak-to-peak   %.2f  %.2f  %.2f\n",high[j]-low[j],high[j+1]-low[j+1],high[j+2]-low[j+2]);
  }
  Serial.println("Send 7 to repeat or ? for menu.");
}

void sampleImu() {
  float values[7];
  if (!readImuValues(values)) {
    imu=0;
    ++errors;
    Serial.println(view==RAW ? "ERR,IMU_READ" : "IMU stopped responding. Send 3 to retry.");
    return;
  }
  if (view!=RAW) {
    Serial.printf("Acceleration X/Y/Z (m/s^2)  %.2f  %.2f  %.2f   |   Rotation X/Y/Z (deg/s)  %.1f  %.1f  %.1f   |   %.1f C\n",
      values[0],values[1],values[2],values[4]*RAD_TO_DEG,values[5]*RAD_TO_DEG,values[6]*RAD_TO_DEG,values[3]);
    return;
  }
  Serial.printf("I,%lu",millis());
  for (float v:values) {
    Serial.printf(",%.6f",v);
  }
  Serial.println();
}

bool startTof() {
  if (ranging) return true;
  if (!openBus(false)) return false;
  if (!probe(Wire,pins::tofAddress)) return problem("No reply at 0x29.");
  laser.setBus(&Wire);
  laser.setTimeout(500);
  if (!laser.init()) return problem("0x29 answered but VL53L1X initialization failed.");
  if (!laser.setDistanceMode(VL53L1X::Long) || !laser.setMeasurementTimingBudget(50000))
    return problem("VL53L1X timing or long range mode setup failed.");
  laser.startContinuous(100);
  if (laser.last_status) return problem("VL53L1X start command failed.");
  rangeTime=millis();
  ranging=true;
  return true;
}

void sampleTof() {
  bool ready=laser.dataReady();
  if (!laser.last_status && !ready && millis()-rangeTime<500) return;
  if (!laser.last_status && ready) {
    unsigned mm=laser.read(false);
    unsigned status=laser.ranging_data.range_status;
    if (!laser.last_status && !laser.timeoutOccurred()) {
      rangeTime=millis();
      bool valid=status==0 && mm && mm<65535;
      if (view==RAW) {
        Serial.printf("T,%lu,%u,",rangeTime,status);
        if (valid) Serial.println(mm);
        else Serial.println("NA");
      } else if (rangeTime-displayed>=500) {
        displayed=rangeTime;
        if (valid) Serial.printf("Distance  %.1f cm\n",mm/10.0);
        else Serial.printf("No valid distance (status %u). Try a flat target nearby.\n",status);
      }
      return;
    }
  }
  ++errors;
  ranging=false;
  Serial.println(view==RAW ? "ERR,TOF_READ" : "Distance sensor read failed or timed out. Send 6 to check the bus.");
}

void report() {
  Encoder copy[2];
  portENTER_CRITICAL(&lock);
  uint32_t now=millis();
  copy[0]=wheels[0];
  copy[1]=wheels[1];
  portEXIT_CRITICAL(&lock);
  Serial.printf("B1,%lu,%lu,%s,%lu,%d",now,seq++,fault?"FAULT":armed?"ARMED":"DISARMED",errors,enc);
  for (auto &e:copy)
    Serial.printf(",%lld,%lu,%lu,%lu,%u",e.count,e.illegal,e.aEdges,e.bEdges,e.ab);
  Serial.println();
}

void stopDrive(bool failed) {
  // The finite hardware waveform ends LOW; interrupted transfers are disabled first.
  armed=false;
  stopped=millis();
  fault=failed;
  if (failed) ++errors;
}

// Each run is one finite RMT transaction. The ISR refills hardware memory
// while it runs, without forcing the output low between groups of cycles.
static rmt_symbol_word_t waveform[manualRunMs*1000/cycleUs];
static rmt_channel_handle_t outputs[4]{};
static rmt_encoder_handle_t copyEncoder;
static volatile bool txDone=false;

bool IRAM_ATTR onMotorDone(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *) {
  txDone=true;
  return false;
}

bool initOutputs() {
  for (int pin:pins::motor) {
    pinMode(pin,OUTPUT);
    digitalWrite(pin,LOW);
  }
  rmt_copy_encoder_config_t copy{};
  if (rmt_new_copy_encoder(&copy,&copyEncoder)!=ESP_OK) return false;
  rmt_tx_event_callbacks_t callbacks{};
  callbacks.on_trans_done=onMotorDone;
  for (int i=0;i<4;i++) {
    rmt_tx_channel_config_t cfg{};
    cfg.gpio_num=gpio_num_t(pins::motor[i]);
    cfg.clk_src=RMT_CLK_SRC_DEFAULT;
    cfg.resolution_hz=1000000;
    cfg.mem_block_symbols=64;
    cfg.trans_queue_depth=1;
    cfg.flags.init_level=0;
    if (rmt_new_tx_channel(&cfg,&outputs[i])!=ESP_OK ||
        rmt_tx_register_event_callbacks(outputs[i],&callbacks,nullptr)!=ESP_OK ||
        rmt_enable(outputs[i])!=ESP_OK) return false;
  }
  return true;
}

bool finishMotor(rmt_channel_handle_t channel, bool interrupted) {
  // Disable cancels an in-flight transaction. Drain its descriptor and reset
  // the copy cursor before the next run (including a different wheel).
  if (interrupted && rmt_disable(channel)!=ESP_OK) return false;
  if (rmt_tx_wait_all_done(channel,20)!=ESP_OK) return false;
  if (!interrupted) return true;
  return rmt_encoder_reset(copyEncoder)==ESP_OK && rmt_enable(channel)==ESP_OK;
}

void runPulse() {
  int active=pulse.pinIndex/2;
  rmt_channel_handle_t channel=outputs[pulse.pinIndex];
  unsigned cycles=pulse.length*1000/cycleUs;
  for (unsigned i=0;i<cycles;i++) {
    unsigned high=pulse.highUs(i*cycleUs/1000);
    auto &sym=waveform[i];
    // Zero duration is an RMT end marker. Split 0% and 100% into equal
    // halves at the same logic level so every period lasts exactly 2 ms.
    sym.level0=high!=0;
    sym.level1=high==cycleUs;
    sym.duration0=(high && high<cycleUs) ? high : cycleUs/2;
    sym.duration1=cycleUs-sym.duration0;
  }
  rmt_transmit_config_t cfg{};
  cfg.flags.eot_level=0;
  txDone=false;
  portENTER_CRITICAL(&lock);
  Encoder before[2]={wheels[0],wheels[1]};
  uint32_t last=pulse.start=millis();
  portEXIT_CRITICAL(&lock);
  const char *failure=nullptr;
  bool cancelled=false;
  bool lostMotion=false;
  int64_t lastCount=before[active].count;
  uint32_t lastMotion=pulse.start;
  int64_t holdCount=0;
  uint32_t holdStart=0;
  bool measuring=false, measured=false;
  float rpm=0;
  bool started=!Serial.available() &&
    rmt_transmit(channel,copyEncoder,waveform,cycles*sizeof(waveform[0]),&cfg)==ESP_OK;
  if (!started) failure="PWM did not start";
  while (started && !txDone) {
    if (Serial.available()) { cancelled=true; break; }
    delay(1);
    uint32_t now=millis();
    uint32_t elapsed=now-pulse.start;
    if (now-last>25 || elapsed>pulse.length+25) { failure="Run timing interrupted"; break; }
    last=now;
    portENTER_CRITICAL(&lock);
    int64_t count=wheels[active].count;
    bool unexpected=wheels[active].illegal!=before[active].illegal ||
      wheels[1-active].illegal!=before[1-active].illegal ||
      wheels[1-active].aEdges!=before[1-active].aEdges ||
      wheels[1-active].bEdges!=before[1-active].bEdges;
    portEXIT_CRITICAL(&lock);
    if (unexpected) { failure="Unexpected encoder activity"; break; }
    if (Serial.available()) { cancelled=true; break; }
    if (view!=RAW) {
      if (!measuring && elapsed>=manualRampMs) {
        holdStart=now;
        holdCount=count;
        measuring=true;
      } else if (measuring && !measured && elapsed>=manualRampMs+manualHoldMs) {
        // Provisional 454 counts/revolution from ten hand turns per side.
        rpm=60000.0f*llabs(count-holdCount)/(454.0f*(now-holdStart));
        measured=true;
      }
      // Require net progress rather than counting a single edge bouncing.
      if (llabs(count-lastCount)>=2) {
        lastCount=count;
        lastMotion=millis();
      } else if (millis()-lastMotion>=motionCheckMs) {
        lostMotion=true;
        break;
      }
    }
  }
  if (started && !finishMotor(channel,!txDone)) {
    failure="PWM shutdown failed";
    pwm=false;
    cancelled=false;
  }
  if (started && !cancelled && !failure && !lostMotion && millis()-pulse.start+3<pulse.length)
    failure="PWM ended early";
  if (cancelled && view!=RAW) {
    stopDrive(false);
    Serial.println("Stopped.");
    return;
  }
  stopDrive(failure!=nullptr || cancelled);
  portENTER_CRITICAL(&lock);
  Encoder after[2]={wheels[0],wheels[1]};
  uint32_t end=millis();
  portEXIT_CRITICAL(&lock);
  if (view!=RAW) {
    const int other=1-active;
    const char *name=active?"Right":"Left";
    const int result=direction(active,before,after);
    const uint32_t a=after[active].aEdges-before[active].aEdges;
    const uint32_t b=after[active].bEdges-before[active].bEdges;
    if (after[0].illegal!=before[0].illegal || after[1].illegal!=before[1].illegal)
      failure="Invalid encoder transition";
    else if (after[other].aEdges!=before[other].aEdges || after[other].bEdges!=before[other].bEdges)
      failure="Other wheel encoder changed";
    if (failure && !fault) stopDrive(true);

    Serial.printf("%s | %u%% requested | %lu ms | ",name,pulse.percent,end-pulse.start);
    if (failure) {
      Serial.printf("%s. Cut power and inspect. %s\n",failure,pwm?"Then send RESET.":"Reboot after inspection.");
    } else if (lostMotion) {
      Serial.println("Stopped early: no encoder progress for 250 ms. Check the wheel and encoder.");
    } else if (result) {
      Serial.print(result>0?"Forward":"Reverse");
      if (measured) Serial.printf(" | %.1f RPM",rpm);
      Serial.println();
    } else if (!a && !b) {
      Serial.println("No encoder movement. Check drive power and free rotation. No reset needed.");
    } else {
      Serial.printf("Direction unclear (A %lu, B %lu edges). No reset needed.\n",a,b);
    }
    return;
  }
  Serial.printf("P,%lu,%lu,D%d,%d,%s",pulse.start,end,pulse.pinIndex,pulse.rawDuty,fault?"ABORT":"DONE");
  for (int i=0;i<2;i++)
    Serial.printf(",%lld,%lu",after[i].count-before[i].count,after[i].illegal-before[i].illegal);
  Serial.println();
  report();
}

bool command(const char *s) {
  if (!strcmp(s,"STOP")) { stopDrive(fault); return true; }
  if (!strcmp(s,"RESET")) { stopDrive(false); return !fault; }
  if (armed) {
    if (millis()-armTime>=10000 || strncmp(s,token,9) ||
        !pulse.parse(s+9,rawMaxDuty,rawMaxMs)) return false;
    runPulse();
    return !fault;
  }
  if (!strcmp(s,"STATUS") || !strcmp(s,"RAW")) { report(); return true; }
  if (!strcmp(s,"ENC")) { encoders(); return true; }
  if (!strcmp(s,"IMU")) return startImu();
  if (!strcmp(s,"TOF")) return startTof();
  if (!strcmp(s,"ARM") && pwm && enc && !fault && !imu && !ranging &&
      millis()-stopped>=restMs) {
    snprintf(token,sizeof(token),"%08lx ",(unsigned long)esp_random());
    armed=true;
    armTime=millis();
    Serial.printf("KEY,%.8s\n",token);
    return true;
  }
  return false;
}

void motorHelp() {
  Serial.printf("lf / lb = left forward / backward | rf / rb = right forward / backward\n");
  Serial.printf("Example: rf20 | 1-%u%% PWM for %u ms plus ramps | 0 stops\n",maxPercent,manualHoldMs);
}

void menu() {
  view=MENU;
  Serial.println("\n=== Robot bench | manual motors v8 ===");
  if (pwm) motorHelp();
  else Serial.println("Output initialization failed. Keep motor supply OFF and reboot.");
  if (fault) Serial.println("Drive fault latched. Check hardware before RESET.");
  Serial.println("1  Wheel counts     2  Distance     3  Motion (IMU)");
  Serial.println("4  Left calibration     5  Right calibration");
  Serial.println("6  Check both sensor connections    7  Stationary IMU test");

  Serial.println("Send a number. ? returns here. STATUS shows the current state.");
}

void snapshot(Encoder *out) {
  portENTER_CRITICAL(&lock);
  out[0]=wheels[0];
  out[1]=wheels[1];
  portEXIT_CRITICAL(&lock);
}

void showCounts(bool finish) {
  Encoder now[2];
  snapshot(now);
  int64_t delta[2];
  for (int i=0;i<2;i++) delta[i]=now[i].count-baseline[i].count;
  if (view==COUNTS) {
    Serial.printf("Left  %+lld     Right  %+lld     counts since start\n",delta[0],delta[1]);
    if (now[0].illegal!=baseline[0].illegal || now[1].illegal!=baseline[1].illegal)
      Serial.println("Invalid encoder transitions detected. Check both signals before calibration.");
    return;
  }
  int i=view==RIGHT_TRIAL;
  const char *side=i?"Right":"Left";
  if (!finish) {
    Serial.printf("%s wheel  %+lld counts    |    Send DONE after 10 forward turns\n",side,delta[i]);
    return;
  }
  uint32_t a=now[i].aEdges-baseline[i].aEdges, b=now[i].bEdges-baseline[i].bEdges;
  if (now[1-i].aEdges!=baseline[1-i].aEdges || now[1-i].bEdges!=baseline[1-i].bEdges ||
      now[1-i].illegal!=baseline[1-i].illegal)
    Serial.println("Other wheel also registered activity. Check channel assignment and repeat.");
  else if (!a || !b)
    Serial.println("Missing encoder edges. Check power and both A/B signals.");
  else if (now[i].illegal!=baseline[i].illegal || llabs(delta[i])!=int64_t(a)+b)
    Serial.println("Skipped states or direction changes. Repeat smoothly in one direction.");
  else
    Serial.printf("%s wheel, assuming 10 forward turns: %.2f counts/revolution, forward sign %s. Repeat to confirm.\n",
                  side,llabs(delta[i])/10.0,delta[i]>0?"+1":"-1");
  view=MENU;
  Serial.println("Send 4 or 5 to repeat, or ? for menu.");
}

void manualMotor(const char *s) {
  if (!pulse.manual(s,maxPercent,manualRunMs)) {
    Serial.printf("Use rf20 or lb60 (maximum %u%%).\n",maxPercent);
    return;
  }
  if (!pulse.percent) {
    view=MENU;
    stopDrive(fault);
    Serial.println("Stopped.");
    return;
  }
  if (!pwm || fault) {
    Serial.println(pwm ? "Isolate motor power and inspect before RESET." : "PWM unavailable. Isolate motor power and reboot.");
    return;
  }
  if (millis()-stopped<restMs) {
    Serial.println("Wait for a full stop and two seconds between moves.");
    return;
  }
  // Leave the sensor display before sampling for motion. No I2C during drive.
  view=MENU;
  encoders();
  Encoder start[2], current[2];
  snapshot(start);
  delay(100);
  // Consume the LF if the CRLF terminator was split across USB packets.
  if (Serial.peek()=='\n') Serial.read();
  snapshot(current);
  for (int i=0;i<2;i++) {
    if (start[i].aEdges!=current[i].aEdges || start[i].bEdges!=current[i].bEdges ||
        start[i].illegal!=current[i].illegal) {
      Serial.println("Wait for both wheels to stop.");
      return;
    }
  }
  if (Serial.available()) {
    stopDrive(false);
    Serial.println("Stopped.");
    return;
  }
  runPulse();
}

void interactive(char *s) {
  for (char *c=s;*c;c++) *c=toupper((unsigned char)*c);
  if ((*s=='L' || *s=='R') && (s[1]=='F' || s[1]=='B' || s[1]==' ')) {
    manualMotor(s);
    return;
  }
  if (!strcmp(s,"8")) {
    view=MENU;
    motorHelp();
    return;
  }
  if (!strcmp(s,"0") || !strcmp(s,"STOP")) {
    view=MENU;
    stopDrive(fault);
    Serial.println("Stopped. Send ? for help.");
    return;
  }
  if (!strcmp(s,"RAW") && !armed) { view=RAW; report(); return; }
  if (!strcmp(s,"RESET")) {
    stopDrive(false);
    menu();
  } else if (!strcmp(s,"MENU") || !strcmp(s,"HELP") || !strcmp(s,"?")) {
    menu();
  } else if (!strcmp(s,"7")) {
    stationaryCheck();
  } else if (!strcmp(s,"6") || !strcmp(s,"SCAN")) {
    view=MENU;
    if (inspectBus(false) && startTof()) Serial.println("Distance sensor initialized. Send 2 for readings.");
    if (inspectBus(true) && startImu()) Serial.println("IMU initialized. Send 3 for readings.");
    Serial.println("Check finished. Send ? for menu.");
  } else if (!strcmp(s,"STATUS")) {
    Serial.printf("Drive %s | Encoders %s | Distance %s | IMU %s\n",
      fault?"fault":pwm?"disarmed":"locked",enc?"enabled":"off",ranging?"initialized":"off",imu?"initialized":"off");
  } else if (!strcmp(s,"1") || !strcmp(s,"ENC") || !strcmp(s,"4") || !strcmp(s,"5")) {
    encoders();
    snapshot(baseline);
    view=*s=='4'?LEFT_TRIAL:*s=='5'?RIGHT_TRIAL:COUNTS;
    if (view==COUNTS) Serial.println("Turn one wheel by hand. Send 1 to zero the display, ? for menu.");
    else Serial.printf("Mark the %s wheel. Turn ONLY that wheel forward exactly 10 full turns by hand, then send DONE.\n",
                       view==LEFT_TRIAL?"LEFT":"RIGHT");
  } else if (!strcmp(s,"DONE") && (view==LEFT_TRIAL || view==RIGHT_TRIAL)) {
    showCounts(true);
  } else if (!strcmp(s,"2") || !strcmp(s,"TOF")) {
    view=DISTANCE;
    rangeTime=millis();
    if (startTof()) Serial.println("Place a flat target in front. Send ? for menu.");
    else Serial.println("Send 6 to check connections or 2 to retry.");
  } else if (!strcmp(s,"3") || !strcmp(s,"IMU")) {
    view=MOTION;
    if (startImu()) Serial.println("Hold still, then tilt slowly. Send ? for menu.");
    else Serial.println("Send 6 to check connections or 3 to retry.");
  } else Serial.println("Unknown choice. Send ? for menu.");
}

void setup() {
  pwm=initOutputs();
  fault=!pwm;
  Serial.begin(115200);
  stopped=millis()-restMs;
  menu();
}

void loop() {
  static uint32_t beat=0, inertial=0, distance=0;
  static bool discard=false;
  if (armed && millis()-armTime>=10000) stopDrive(true);
  if (line.expired(millis())) {
    discard=true;
    if (view==RAW) {
      stopDrive(true);
      Serial.println("ERR,PARTIAL");
    } else Serial.println("Incomplete command. Select New Line in Serial Monitor and send again.");
    line=Line{};
  }
  for (int n=0;n<48 && Serial.available();n++) {
    int c=Serial.read();
    if (discard) { discard=c!='\n'; continue; }
    if (view!=RAW) {
      if (c=='\r' && Serial.peek()=='\n') continue;
      if (c=='\r' && !strcmp(line.data,"RAW")) continue;
      if (c=='\r') c='\n';
      if (c=='\n' && !line.size) continue;
      int parsed=line.feed(c,millis());
      if (!parsed) continue;
      if (parsed<0) {
        Serial.println("Invalid input. Send ? for menu.");
        discard=true;
      } else interactive(line.data);
      line=Line{};
      break;
    }
    int result=line.feed(c,millis());
    if (!result) continue;
    if (result<0 || !command(line.data)) {
      stopDrive(true);
      discard=c!='\n';
      Serial.println("ERR,COMMAND");
    } else Serial.println("OK");
    line=Line{};
    break;
  }
  if (view!=RAW) {
    if (view==DISTANCE && ranging && millis()-distance>=10) { distance=millis(); sampleTof(); }
    if (view!=DISTANCE && view!=MENU && millis()-displayed>=500) {
      displayed=millis();
      if (view==MOTION) { if (imu) sampleImu(); }
      else showCounts(false);
    }
    delay(1);
    return;
  }
  if (millis()-beat>=100) { beat=millis(); report(); }
  if (imu && millis()-inertial>=40) { inertial=millis(); sampleImu(); }
  if (ranging && millis()-distance>=10) { distance=millis(); sampleTof(); }
  delay(1);
}
