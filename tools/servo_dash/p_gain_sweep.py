"""Static stiffness sweep: hold policy HOME at working P 5/10/16/32/5 and log position error, load and current per servo.
Run on the Pi with the dashboard stopped (./stop.sh). Needs /tmp/readp.py helpers (see agent-logs 2026-12-11). Torque goes on.
"""
import json, serial, time, sys
from pathlib import Path
exec(open("/tmp/readp.py").read().split("for path, board")[0])  # pkt, read1, IDS, cal
def write(p, sid, addr, vals):
    p.reset_input_buffer(); req=pkt(sid,0x03,[addr]+vals); p.write(req); p.flush()
    buf=p.read(len(req)+6); buf=buf[len(req):] if buf[:len(req)]==req else buf
    i=buf.find(b"\xff\xff"); return None if i<0 or len(buf)<i+6 else buf[i+4]
def u16(b): return int.from_bytes(b,"little") if isinstance(b,(bytes,bytearray)) else None
def s10(v): return -(v & 0x3FF) if v & 0x400 else v
NAME={20:"L_hip_yaw",21:"L_hip_roll",22:"L_hip_pitch",23:"L_knee",24:"L_ankle",10:"R_hip_yaw",11:"R_hip_roll",12:"R_hip_pitch",13:"R_knee",14:"R_ankle",30:"neck_pitch",31:"head_pitch",32:"head_yaw",33:"head_roll",34:"mouth"}
home={int(k):int(v) for k,v in cal["poses"]["policy_home"]["positions"].items()}; home[34]=2048
ports={}
for path, board in cal["ports"].items(): ports[board]=serial.Serial(path,1000000,timeout=0.05)
bus={sid:ports[b] for b,ids in IDS.items() for sid in ids}
ALL=sorted(bus)
def setP(v):
    for s in ALL: write(bus[s],s,50,[v])
    return {s:read1(bus[s],s,50) for s in ALL}
def check():
    bad=[s for s in ALL if read1(bus[s],s,40)!=1]
    if bad: print("ABORT: torque not on for", bad); torque_off_safe(); sys.exit(1)
def torque_off_safe(): pass  # leave state as is; servos that lost power are already limp
# 1. all P 5, hold where they are, torque on
print("P set", setP(5))
start={}
for s in ALL:
    p=u16(read1(bus[s],s,56,2)); start[s]=p
    write(bus[s],s,42,[p&0xFF,p>>8]); write(bus[s],s,40,[1])
print("start", {NAME[s]:start[s] for s in ALL})
# 2. move to HOME over 5 s, smoothstep
N=125
for k in range(1,N+1):
    a=k/N; a=a*a*(3-2*a)
    for s in ALL:
        v=round(start[s]+(home[s]-start[s])*a); write(bus[s],s,42,[v&0xFF,v>>8])
    time.sleep(0.04)
time.sleep(1.0); check()
res={}
for P in [5,10,16,32,5]:
    got=setP(P); time.sleep(2.0); check()
    acc={s:[] for s in ALL}
    t0=time.time()
    while time.time()-t0<1.5:
        for s in ALL:
            pos=u16(read1(bus[s],s,56,2)); load=u16(read1(bus[s],s,60,2)); cur=u16(read1(bus[s],s,69,2))
            if None not in (pos,load,cur): acc[s].append((pos-home[s], s10(load)/10, (cur&0x7FFF)*6.5))
    row={}
    for s in ALL:
        a=acc[s]; n=len(a) or 1
        row[NAME[s]]=dict(err=round(sum(x[0] for x in a)/n,1), err_deg=round(sum(x[0] for x in a)/n*360/4096,2), load_pct=round(sum(x[1] for x in a)/n,1), max_load=max((abs(x[1]) for x in a),default=None), mA=round(sum(x[2] for x in a)/n), n=len(a), P=got[s])
    res[f"P{P}" if f"P{P}" not in res else f"P{P}_again"]=row
    print("== P", P, "volt", read1(bus[10],10,62), "/10 V")
    for nm,r in row.items(): print("   %-12s err %6.1f steps (%6.2f deg)  load %6.1f%% max %5s  %5d mA  P %s"%(nm,r["err"],r["err_deg"],r["load_pct"],r["max_load"],r["mA"],r["P"]))
check()
json.dump(res,open("/tmp/ptest_result.json","w"),indent=1)
print("DONE: holding HOME at P 5, torque on")
