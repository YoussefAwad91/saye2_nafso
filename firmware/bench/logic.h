#pragma once
#include <stdint.h>
#include <string.h>
#include "settings.h"

struct Encoder {
  int64_t count = 0;
  uint32_t illegal = 0, aEdges = 0, bEdges = 0;
  unsigned ab = 0;

  inline __attribute__((always_inline)) void update(unsigned next) {
    unsigned diff = ab ^ next;
    if (diff == 3) ++illegal;
    else if (diff) {
      if (diff == 2) ++aEdges;
      else ++bEdges;
      // 00 -> 01 -> 11 -> 10 -> 00 is positive.
      count += ((ab >> 1) ^ (next & 1)) ? 1 : -1;
    }
    ab = next;
  }
};

// Forward signs after the front/back correction of 23 Dec 2026: left negative, right positive.
// (Ten hand turns had been recorded as left +4540, right -4540 with front and back swapped.)
inline int direction(int side, const Encoder *before, const Encoder *after) {
  const int other=1-side;
  for (int i=0;i<2;i++)
    if (before[i].illegal!=after[i].illegal) return 0;
  if (before[other].aEdges!=after[other].aEdges ||
      before[other].bEdges!=after[other].bEdges) return 0;
  int64_t delta=after[side].count-before[side].count;
  uint32_t a=after[side].aEdges-before[side].aEdges;
  uint32_t b=after[side].bEdges-before[side].bEdges;
  if (!a || !b || (delta<0?-delta:delta)!=int64_t(a)+b) return 0;
  return (delta>0)==(side==1) ? 1 : -1;
}

struct Line {
  char data[48]{};
  unsigned size = 0;
  uint32_t started = 0;
  bool expired(uint32_t now) const { return size && now - started >= 150; }
  int feed(int c, uint32_t now) {
    if (expired(now)) return -1;
    if (c == '\n') {
      data[size] = 0;
      return size ? 1 : -1;
    }
    if (size >= sizeof(data)-1 || c < 32 || c > 126) return -1;
    if (!size) started = now;
    data[size++] = char(c);
    return 0;
  }
};

struct Pulse {
  uint32_t start = 0, length = 0;
  int pinIndex = -1;
  unsigned percent = 0, rawDuty = 0;
  // Serial Monitor normalizes to uppercase. D1 and D3 drive forward, D0 and D2 backward.
  bool manual(const char *s, unsigned ceiling, unsigned ms) {
    if (s[0]!='L' && s[0]!='R') return false;
    if (s[1]!='F' && s[1]!='B' && s[1]!=' ') return false;
    const char *digits=s+2;
    bool reverse=s[1]=='B';
    if (s[1]==' ') {
      reverse=*digits=='-';
      if (reverse || *digits=='+') ++digits;
    }
    if (!*digits) return false;
    unsigned requested=0;
    for (int i=0;digits[i];i++) {
      if (i>2 || digits[i]<'0' || digits[i]>'9') return false;
      requested=requested*10+digits[i]-'0';
    }
    if (requested>100 || requested>ceiling || ms<20 || ms>manualRunMs) return false;
    pinIndex=(s[0]=='R'?2:0)+(reverse?0:1);
    length=ms;
    percent=requested;
    rawDuty=0;
    return true;
  }
  bool parse(const char *s, unsigned cap, unsigned limit) {
    // D0 012 0100 (channel, 8-bit duty, milliseconds)
    if (strlen(s)!=11 || s[0]!='D' || s[1]<'0' || s[1]>'3' ||
        s[2]!=' ' || s[6]!=' ') return false;
    unsigned d=0, t=0;
    for (int i=3; i<11; ++i) {
      if (i==6) continue;
      if (s[i]<'0' || s[i]>'9') return false;
      unsigned &v = i<6 ? d : t;
      v = v*10 + s[i]-'0';
    }
    if (!d || d>cap || t<20 || t>limit) return false;
    pinIndex=s[1]-'0';
    rawDuty=d;
    percent=0;
    length=t;
    return true;
  }
  // At 500 Hz one percentage point is exactly 20 ticks of the 1 MHz clock.
  unsigned highUs(uint32_t elapsed) const {
    unsigned peak=rawDuty ? cycleUs*rawDuty/255 : cycleUs*percent/100;
    if (elapsed >= length) return 0;
    uint32_t ramp = length/4;
    if (ramp>manualRampMs) ramp=manualRampMs;
    if (elapsed < ramp) return peak*elapsed/ramp;
    if (length-elapsed < ramp) return peak*(length-elapsed)/ramp;
    return peak;
  }
};
