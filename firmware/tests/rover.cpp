// Host test for the rover's command rules and wheel logic. Synthetic values only.
#include "../rover/control.h"
#include "../rover/pins.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace rover;

static bool cmd(Drive &d,int src,uint32_t now,const char *fmt,uint32_t a=0,uint32_t b=0,uint32_t c=0,uint32_t e=0,int l=0,int r=0) {
  char s[100];
  snprintf(s,sizeof(s),fmt,a,b,c,e,l,r);
  return d.command(src,s,now);
}
#define DRIVE "DRIVE %u %u %u %u %d %d"

int main() {
  // Frozen pin map.
  static_assert(pins::a[0]==35 && pins::b[0]==34 && pins::a[1]==33 && pins::b[1]==32);
  static_assert(pins::motor[0]==23 && pins::motor[1]==22 && pins::motor[2]==19 && pins::motor[3]==18);
  static_assert(pins::tofSda==21 && pins::tofScl==17 && pins::imuSda==25 && pins::imuScl==26);

  Drive d;
  assert(!cmd(d,phone,1000,DRIVE,1,1000,7,1,50,50) && !d.target[0]);       // not enabled
  assert(cmd(d,phone,1000,"ARM %u %u %u",d.epoch,1000,7) && d.owner==phone);
  assert(cmd(d,phone,1050,DRIVE,d.epoch,1000,7,1,100,-100) && d.target[0]==100 && d.target[1]==-100);
  assert(!cmd(d,uart,1060,DRIVE,d.epoch,1050,7,2,9,9) && d.target[0]==100);  // Pi cannot take over
  assert(!cmd(d,uart,1060,"ARM %u %u %u",d.epoch,1050,8) && d.owner==phone);
  assert(!cmd(d,phone,1450-1,DRIVE,d.epoch,1000,7,2,50,50));                 // late: ignored
  assert(d.owner==phone && !d.fault && d.target[0]==100);                    // but not a fault
  d.expire(1450);                                                            // and it did not extend the lease
  assert(!d.owner && !d.target[0] && d.fault);
  uint32_t old=d.epoch;
  assert(!cmd(d,phone,1500,"ARM %u %u %u",d.epoch,1500,7));                  // fault must be cleared
  assert(cmd(d,phone,1500,"RESET %u %u",d.epoch,1500) && !d.fault && d.epoch!=old);
  assert(!cmd(d,phone,1500,"ARM %u %u %u",old,1500,7));                      // old session cannot enable
  assert(cmd(d,uart,1500,"ARM %u %u %u",d.epoch,1500,9) && d.owner==uart);
  assert(cmd(d,uart,1510,DRIVE,d.epoch,1500,9,5,20,20));
  assert(!cmd(d,uart,1520,DRIVE,d.epoch,1500,9,5,20,20) && d.owner==uart);   // repeated or damaged from the Pi: ignored,
  d.expire(1910); assert(!d.owner && d.fault);                               // and with nothing good after it, the lease stops
  d=Drive{};
  for (const char *bad:{"DRIVE 1 1000 7 1 101 0","DRIVE 1 1000 7 1 5","DRIVE 1 1000 7 1 5 5 5","DRIVE 1 1000 7 1 nan 0","JUMP",""}) {
    d.stop(); d.fault=nullptr; d.epoch=1;
    assert(cmd(d,phone,1000,"ARM %u %u %u",d.epoch,1000,7));
    d.epoch=1;
    assert(!d.command(phone,bad,1000) && !d.owner && !d.target[0]);
  }
  assert(cmd(d,uart,1000,"STOP"));                                           // anyone may stop

  // Full command reaches fully-on duty in 125 ms. Zero is immediate.
  Wheel w; int64_t n=0; uint32_t t=5000;
  for (int i=0;i<25;i++,t+=5) assert(w.tick(100,n+=5,t));
  assert(w.applied==100 && ledDuty(100)==4095 && ledDuty(0)==0 && ledDuty(50)==2048);
  assert(w.tick(0,n,t) && !w.applied);
  // Reversal waits for the wheel to come to rest.
  for (int i=0;i<200;i++,t+=5) { w.tick(100,n+=5,t); }
  for (int i=0;i<100;i++,t+=5) { w.tick(-100,n+=2,t); assert(!w.applied); }
  for (int i=0;i<60;i++,t+=5) w.tick(-100,n-=(w.applied?5:0),t);
  assert(w.applied==-100);
  // Stall: 0.4 s at strong power, 1 s at weak power.
  for (int p:{100,20}) {
    Wheel s; uint32_t t0=t; 
    while (s.tick(p,0,t)) t+=5;
    assert(t-t0==(p==100?400u:1000u));
  }
  Frame f; int got=0;
  for (const char *c="STOP\n";*c;c++) got=f.feed(*c,1);
  assert(got==1 && !strcmp(f.bytes,"STOP"));
  for (int i=0;i<81;i++) got=f.feed('A',1);
  assert(got==-1 && !f.feed('\n',1) && !f.feed('G',1));
  puts("rover logic OK");
}
