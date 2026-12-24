"""Summarize a single marked B1 trial without modifying the raw log."""
import argparse
import json
import math
import statistics as stats


def wheel(first, last, index, turns=None, scale=None, circumference=None):
    col = 6 + 5*index
    delta, bad, a, b = [int(last[k])-int(first[k]) for k in range(col, col+4)]
    seconds = ((int(last[1])-int(first[1])) % 2**32)/1000
    if seconds <= 0 or bad or min(a,b)<0 or abs(delta)>a+b:
        raise ValueError("Bad transition, counter reset or invalid time")
    rate = delta/seconds
    result = dict(counts=delta, counts_s=rate, a_edges=a, b_edges=b,
                  a_edges_s=a/seconds, b_edges_s=b/seconds, seconds=seconds)
    if turns is not None:
        if not turns or not delta or not min(a,b) or abs(delta)!=a+b:
            raise ValueError("Need clean, one-direction A/B motion and signed turns")
        result.update(cpr=abs(delta/turns), forward_sign=1 if delta*turns>0 else -1)
    if scale is not None:
        if not math.isfinite(scale) or not scale:
            raise ValueError("Supply signed CPR")
        result.update(rpm=60*rate/scale, rad_s=math.tau*rate/scale)
        if circumference is not None:
            if not math.isfinite(circumference) or circumference<=0:
                raise ValueError("Invalid circumference")
            result["m_s"]=circumference*rate/scale
    return result


def trial(lines):
    rows = []
    active = False
    for line in lines:
        host, kind, value = json.loads(line)
        if kind=="note" and value=="start":
            if active:
                raise ValueError("Duplicate start")
            active=True
        elif active and kind=="note" and value=="end":
            return rows
        elif active and kind=="partial":
            raise ValueError("Truncated serial frame")
        elif active and kind=="rx":
            row=value.split(",")
            if row[0] in ("BOOT","ERR"):
                raise ValueError(value)
            if row[0] in ("B1","T","I","P"):
                rows.append(row)
    raise ValueError("Mark a trial with #start and #end")


def summarize(rows, side, turns=None, scale=None, circumference=None, target=None):
    beats=[r for r in rows if r[0]=="B1"]
    if len(beats)<2 or any(len(r)!=16 or r[3]=="FAULT" for r in beats):
        raise ValueError("Need at least two healthy B1 frames")
    for x,y in zip(beats,beats[1:]):
        if int(y[2])!=int(x[2])+1 or not 0<(int(y[1])-int(x[1]))%2**32<=500:
            raise ValueError("Stale or missing heartbeat")
    result={}
    if all(r[5]=="1" for r in beats):
        for i,key in enumerate(("L","R")):
            result[key]=wheel(beats[0],beats[-1],i,turns if key==side else None,
                              scale if key==side else None,circumference if key==side else None)
    elif turns is not None or scale is not None:
        raise ValueError("Enable ENC before the trial")
    ranges=[r for r in rows if r[0]=="T"]
    if ranges:
        valid=[int(r[3]) for r in ranges if r[2]=="0" and r[3]!="NA"]
        result["tof"]=dict(samples=len(ranges), valid_fraction=len(valid)/len(ranges))
        if valid:
            result["tof"].update(mean_mm=stats.mean(valid), variance_mm2=stats.pvariance(valid))
            if target is not None:
                result["tof"]["mae_mm"]=stats.mean(abs(v-target) for v in valid)
    imu=[list(map(float,r[2:])) for r in rows if r[0]=="I"]
    if imu:
        result["imu"]={name:dict(mean=stats.mean(v),sd=stats.pstdev(v))
                       for name,v in zip("ax ay az temp gx gy gz".split(),zip(*imu))}
    result["pulses"]=[]
    for r in rows:
        if r[0]!="P":
            continue
        ms=(int(r[2])-int(r[1]))%2**32
        if r[5]!="DONE" or not 0<ms<=300 or int(r[7]) or int(r[9]):
            raise ValueError("Aborted or invalid pulse")
        pulse=dict(channel=r[3],peak_duty=int(r[4]),duration_ms=ms)
        for key,col in (("L",6),("R",8)):
            rate=int(r[col])*1000/ms
            pulse[key]=dict(counts_s=rate)
            if key==side and scale:
                pulse[key].update(rpm=60*rate/scale,rad_s=math.tau*rate/scale)
                if rate:
                    pulse[key]["observed_direction"]="forward" if rate/scale>0 else "reverse"
        result["pulses"].append(pulse)
    return result


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("log")
    p.add_argument("--side", choices=["L","R"])
    p.add_argument("--turns",type=int,help="positive forward, negative backward")
    p.add_argument("--signed-cpr",type=float)
    p.add_argument("--circumference-m",type=float)
    p.add_argument("--target-mm",type=float)
    args=p.parse_args()
    if (args.turns is not None or args.signed_cpr is not None) and not args.side:
        p.error("Choose --side L or R")
    if args.circumference_m is not None and args.signed_cpr is None:
        p.error("Supply --signed-cpr")
    with open(args.log,encoding="utf8") as stream:
        print(json.dumps(summarize(trial(stream),args.side,args.turns,args.signed_cpr,
                                   args.circumference_m,args.target_mm),indent=2))
