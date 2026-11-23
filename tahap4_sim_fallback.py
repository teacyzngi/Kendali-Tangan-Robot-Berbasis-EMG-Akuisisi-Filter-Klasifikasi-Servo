"""Simulasi offline detektor fallback Arduino (cermin emg_robot_hand.ino, kalibrasi otomatis)
pada rekaman cek sinyal: % waktu servo menutup per segmen rileks/genggam."""
import glob, numpy as np, pandas as pd
import tahap2_filter as T2
BQ=[[0.837089191,-1.674178381,0.837089191,-1.647459981,0.700896781],[0.927040343,-1.499982783,0.927040343,-1.499982783,0.854080685]]
def firmware(raw, W=500, CAL=1500):   # cermin langsung dari emg_robot_hand.ino (kalibrasi otomatis)
    z=[[0.,0.],[0.,0.]]; e=0.; st=0; c=0; n=0; cs=0.; on=1.2; off=0.7
    out=np.zeros(len(raw)); 
    for i,x in enumerate(np.float32(raw)):
        v=x-512
        for j in range(2):
            b=BQ[j]; y=b[0]*v+z[j][0]; z[j][0]=b[1]*v-b[3]*y+z[j][1]; z[j][1]=b[2]*v-b[4]*y; v=y
        e+=(abs(v)-e)/50
        if n<W: n+=1
        elif n<W+CAL:
            cs+=e
            if n==W+CAL-1: base=cs/CAL; on=max(2.5*base,0.6); off=max(1.6*base,0.35)
            n+=1
        else:
            w=st
            if e>on: w=1
            if e<off: w=0
            if w!=st:
                c+=1
                if c>=25: st=w; c=0
            else: c=0
        out[i]=st
    return out,on,off
if __name__ == "__main__":
    files=sorted(glob.glob("data/tahap4/cek_sinyal_*.csv"))
    for p in files:
        d=pd.read_csv(p); raw=d["raw"].values; lab=d["label"].fillna("").values
        fb,on,off=firmware(raw)
        parts=[f"{l[:3]} {100*fb[s+500:e_].mean():3.0f}%" for s,e_,l in T2.segments(lab) if l]
        print(p[-19:-4], f"ON {on:.2f} OFF {off:.2f} |", " | ".join(parts), "| ganti", int(np.abs(np.diff(fb)).sum()))
