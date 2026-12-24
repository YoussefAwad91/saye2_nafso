#pragma once
#include <stdint.h>
#include <string.h>
#include <stdlib.h>

namespace rover {
// Wheels stop when no fresh DRIVE command arrives for leaseMs.
constexpr uint32_t leaseMs=400, maxAgeMs=350;
constexpr int phone=1, uart=2;
struct Reader {
  const char *p;
  bool number(uint32_t &out, uint32_t limit=UINT32_MAX) {
    if (*p<'0'||*p>'9') return false;
    out=0;
    do {
      uint32_t digit=*p++-'0';
      if (out>limit/10 || (out==limit/10 && digit>limit%10)) return false;
      out=out*10+digit;
    } while (*p>='0' && *p<='9');
    return true;
  }
  bool space(){ if (*p!=' ') return false; ++p; return true; }
  bool percent(int &value){
    bool reverse=*p=='-';
    if (reverse) ++p;
    uint32_t magnitude;
    if (!number(magnitude,100)) return false;
    value=reverse ? -int(magnitude) : int(magnitude);
    return true;
  }
};

struct Drive {
  int owner=0, target[2]{};
  uint32_t epoch=1, client=0, seq=0, last=0;
  const char *fault=nullptr;
  bool outputOK=true;
  void stop(const char *reason=nullptr) {
    owner=0; client=seq=0; target[0]=target[1]=0;
    if (++epoch==0) ++epoch;
    if (reason) fault=reason;
  }
  void expire(uint32_t now) {
    if (owner && now-last>=leaseMs) stop("Link timeout");
  }
  bool reject(int src) {
    if (src==owner) stop("Invalid command");
    return false;
  }
  bool command(int src, const char *s, uint32_t now) {
    expire(now);
    if (!strcmp(s,"GET")) return true;
    if (!strcmp(s,"STOP")) { stop(); return true; }
    bool arm=!strncmp(s,"ARM ",4), reset=!strncmp(s,"RESET ",6);
    if (!arm && !reset && strncmp(s,"DRIVE ",6)) return reject(src);
    Reader r{s+(arm?4:6)};
    uint32_t version,stamp,id,n;
    if (!r.number(version) || !r.space() || !r.number(stamp)) return reject(src);
    if (version!=epoch) return false;
    // A late message is ignored, never obeyed. If they keep coming late, the lease stops the wheels.
    if (now-stamp>maxAgeMs) return false;
    if (reset) {
      if (*r.p || owner || !outputOK) return reject(src);
      fault=nullptr; stop(); return true;
    }
    if (!r.space() || !r.number(id) || !id) return reject(src);
    if (arm) {
      if (*r.p || fault || owner || !outputOK) return reject(src);
      stop(); owner=src; client=id; last=now;
      return true;
    }
    if (src!=owner || id!=client) return false;
    int l,rgt;
    if (!r.space() || !r.number(n) || n<=seq || !r.space() || !r.percent(l)
        || !r.space() || !r.percent(rgt) || *r.p) return reject(src);
    seq=n; last=now; target[0]=l; target[1]=rgt;
    return true;
  }
};

struct Wheel {
  int applied=0, previousSign=0;
  uint32_t quietSince=0, offSince=0, progressAt=0;
  int64_t previous=0, progressCount=0;
  // Immediately remove power on zero or reversal. Reversal also needs encoder quiet.
  bool tick(int target, int64_t count, uint32_t now) {
    if (count!=previous) { previous=count; quietSince=now; }
    int sign=(target>0)-(target<0);
    if (!target || (applied && sign!=previousSign)) {
      if (applied) offSince=now;
      applied=0;
      return true;
    }
    if (!applied) {
      if (previousSign && sign!=previousSign &&
          (now-offSince<300 || now-quietSince<150)) return true;
      previousSign=sign; progressAt=now; progressCount=count;
    }
    if (llabs(count-progressCount)>=2) { progressCount=count; progressAt=now; }
    // Weak commands may not overcome friction, so allow them longer before calling it a stall.
    if (now-progressAt>=(abs(applied)>=40?400u:1000u)) return false;
    // At 200 Hz, 4 points per step takes 125 ms to reach full duty.
    int delta=target-applied;
    applied+=delta>4?4:delta< -4?-4:delta;
    return true;
  }
};
inline unsigned ledDuty(int percent) {
  unsigned v=abs(percent);
  return v==100 ? 4095 : (v*4096+50)/100;
}
struct Frame {
  char bytes[81]{};
  unsigned used=0;
  bool discard=false;
  uint32_t started=0;
  bool expire(uint32_t now) {
    if (!used || now-started<100) return false;
    discard=true; used=0; return true;
  }
  int feed(int c,uint32_t now) {
    if (discard) { if (c=='\n') discard=false; return 0; }
    if (c=='\n') {bytes[used]=0; used=0; return 1;}
    if (used>=80 || c<32 || c>126) {discard=true;used=0;return -1;}
    if (!used) started=now;
    bytes[used++]=char(c);return 0;
  }
};
}
