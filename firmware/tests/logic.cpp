#include "../bench/logic.h"
#include "../bench/settings.h"
#include <cstdio>
#include <cassert>
#include <initializer_list>
int main() {
  Encoder start[2]{}, end[2]{};
  for (unsigned state:{1,3,2,0}) end[0].update(state);
  assert(direction(0,start,end)==-1 && direction(1,start,end)==0);
  for (unsigned state:{2,3,1,0}) end[1].update(state);
  assert(!direction(0,start,end) && !direction(1,start,end));
  end[0]=Encoder{};
  assert(direction(1,start,end)==-1);
  end[1].update(3);
  assert(!direction(1,start,end));
  end[1]=Encoder{};
  for (unsigned state:{1,3,2,0}) end[1].update(state);
  assert(direction(1,start,end)==1);
  Encoder e;
  for (unsigned state:{1,3,2,0}) e.update(state);
  assert(e.count==4 && e.aEdges==2 && e.bEdges==2);
  for (unsigned state:{2,3,1,0}) e.update(state);
  assert(e.count==0 && !e.illegal);
  e.update(3);
  e.update(3);
  assert(e.illegal==1 && !e.count);
  Line l;
  assert(!l.feed('A',0xfffffff0) && l.expired(150));
  assert(l.feed('\n',151)<0);
  l=Line{};
  for (int i=0;i<47;i++) assert(!l.feed('A',0));
  assert(l.feed('B',0)<0);
  l=Line{};
  assert(!l.feed('X',1) && l.feed('\n',2)==1 && !strcmp(l.data,"X"));
  Pulse p;
  assert(p.manual("RF20",100,200) && p.pinIndex==3 && p.percent==20);
  assert(p.manual("LB60",100,200) && p.pinIndex==0 && p.percent==60);
  assert(p.manual("LF100",100,200) && p.pinIndex==1 && p.percent==100);
  assert(p.manual("RB35",100,200) && p.pinIndex==2 && p.percent==35);
  assert(p.manual("RF0",100,200) && !p.percent);
  for (auto s:{"RF","LF-20","LB+60","RB101","RF20%","LF 20","RB0000"})
    assert(!p.manual(s,100,200));
  for (int speed=-100; speed<=100; ++speed) {
    char cmd[12];
    std::snprintf(cmd,sizeof(cmd),"L %d",speed);
    assert(p.manual(cmd,maxPercent,manualRunMs));
    assert(p.pinIndex==(speed>=0));
    for (unsigned ms=manualRampMs;ms<manualRampMs+manualHoldMs;ms+=cycleUs/1000)
      assert(p.highUs(ms)*100==cycleUs*(speed<0?-speed:speed));
    assert(p.highUs(0)==0 && p.highUs(manualRunMs)==0);
  }
  assert(p.manual("R -100",maxPercent,manualRunMs) && p.pinIndex==2 && p.percent==100);
  for (auto s:{"L 101","R -101","L 1000","R 99x"})
    assert(!p.manual(s,maxPercent,manualRunMs));
  for (auto s:{"D0","R -","L","R -26","L 100","R 2x","L 2 0","L --2","X 5"})
    assert(!p.manual(s,25,200));
  assert(p.manual("L 15",25,200) && p.pinIndex==1 && p.percent==15);
  assert(p.manual("L -15",25,200) && p.pinIndex==0 && p.percent==15);
  assert(p.manual("R +25",25,200) && p.pinIndex==3 && p.percent==25);
  assert(p.manual("R -10",25,200) && p.pinIndex==2 && p.percent==10);
  assert(p.manual("R 0",25,200) && !p.percent);
  assert(p.manual("LB60",maxPercent,manualRunMs));
  unsigned held=0;
  for (unsigned t=0;t<p.length;t+=cycleUs/1000)
    if (p.highUs(t)==1200) held+=cycleUs/1000;
  assert(held>=3000 && p.length==3200 && !p.highUs(3200));
  assert(!p.parse("D0 040 3200",rawMaxDuty,rawMaxMs));
  for (auto s:{"D4 010 0100","D1 000 0100","D0 050 0100","D0 010 0251",
              "D3 -01 0100","D2 010 0100x","D0 010 0000"})
    assert(!p.parse(s,32,250));
  assert(p.parse("D3 020 0100",32,250));
  assert(!p.highUs(0) && p.highUs(50)==156 && p.highUs(90)==62 && !p.highUs(100));
}
