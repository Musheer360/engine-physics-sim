"""Check complete 48 kHz captures. Run after capture_audio.exe, with numpy and scipy."""
from pathlib import Path
import csv
import sys
import wave
from collections import defaultdict

import numpy as np
from scipy import signal, ndimage

root = Path(sys.argv[1] if len(sys.argv)>1 else "tests/captures")
rows = []
lines = defaultdict(set)
errors = []
fi = []
orders = [(3,6,9,12), (3,6,9,12), (2,4,6,8), (2,4,6,8),
          (0.5,1,1.5,2), (0.5,1,1.5,2), (1,2,3,4), (6,12,18,24)]


def db(value):
    return 10*np.log10(np.maximum(value, 1e-30))


def check(condition, *why):
    if not condition:
        errors.append(" ".join(map(str, why)))


def measure(path):
    with wave.open(str(path)) as w:
        assert w.getnchannels() == 2 and w.getframerate() == 48000
        n, width = w.getnframes(), w.getsampwidth()
        assert n == (144000 if "coldstart" in path.name else 96000)
        pcm = np.frombuffer(w.readframes(n), dtype=f"<i{width}").reshape(n,2)
        x = pcm / float(1 << (8*width-1))
    t = np.loadtxt(path.with_suffix(".csv"), skiprows=1, delimiter=",")
    name = path.stem
    engine, case = int(name[1]), name[3:-3]
    assert t.shape == (n//48,13) and np.isfinite(t).all()
    delta = np.abs(np.diff(x,axis=0))
    f = np.fft.rfftfreq(n,1/48000)
    spec = abs(np.fft.rfft(x*np.hanning(n)[:,None],axis=0))**2
    power = spec.sum(axis=0)
    hi = spec[(f>=10000)&(f<16000)]
    sfm = (np.exp(np.log(hi+1e-30).mean(axis=0))/hi.mean(axis=0)).max()
    u = db(spec[f>=16000].sum(axis=0)/power).max()
    rpm = np.mean(t[:,1])
    # Narrow, coherent lines relative to both full scale and a local floor.
    # Repeated exact frequencies must recur at different engine speeds.
    ps = spec.max(axis=1)
    peaks = signal.find_peaks(ps,height=(n/4)**2*1e-8)[0]
    spur12 = 0
    for i in peaks[f[peaks] >= 1000]:
        local = np.r_[ps[i-32:i-4],ps[i+5:i+33]]
        if ps[i]<100*np.median(local):
            continue
        if abs(f[i]-12000)<0.51:
            spur12 += 1
        if abs(120*f[i]/max(rpm,1)-round(120*f[i]/max(rpm,1)))>0.04:
            lines[round(f[i])].add((engine,round(rpm/500)))
    row = dict(name=name,rpm=rpm,clicks=int((delta>0.15).sum()),max_step=delta.max(),
               peak=np.abs(x).max(),dc=abs(x.mean(axis=0)).max(),ultra_db=u,sfm=sfm,
               hiss_db=db(hi.sum(axis=0)/power).max(),line12k=spur12,
               correlation=np.corrcoef(x.T)[0,1],rms_db=db(np.mean(x*x)),
               min_gain=t[:,9].min(),max_gain=t[:,9].max(),min_limiter=t[:,10].min(),
               gain_span_db=2*db(t[:,9].max()/t[:,9].min()),lock=t[:,12].mean())
    # Relative order-band power. The bandwidth covers small cycle speed variations.
    def band(hz):
        return db(spec[abs(f-hz)<max(2,hz*0.008)].sum()/power.sum())
    for k,order in enumerate(orders[engine-1]):
        row[f"order{k+1}_db"] = band(order*rpm/60)
    row["blower_db"] = band(t[:,2].mean()*5/60) if engine==7 else 0.
    # Detect repeated short governor swings independently of the slower
    # settling trend. Report the peak-to-peak swing in any 100 ms interval.
    gain_db=20*np.log10(t[:,9])
    fast=ndimage.maximum_filter1d(gain_db,100)-ndimage.minimum_filter1d(gain_db,100)
    row["gain100_db"]=fast.max()
    if case in ("idle","cruise","wot_mid","wot_high","wot_cockpit","wot_bay","highboost_wot"):
        check(fast.max()<1.0,name,"rapid gain change",fast.max())
    if case=="wot_high" and name.endswith("_m0"):
        check(max(row[f"order{k}_db"] for k in range(1,5))>-15,name,"weak engine orders")
    rows.append(row)
    for key,ok in dict(step=row["clicks"]==0,peak=row["peak"]<0.999,dc=row["dc"]<0.0005,
                       ultra=u<-42,flatness=sfm<0.35 or row["hiss_db"]<-65,
                       limiter=row["min_gain"]>0.1001 and row["max_gain"]<3.5999,
                       line=spur12==0,stereo=row["correlation"]>0,
                       cold=case!="coldstart" or (t[0,1]<1 and t[-1,1]>400)).items():
        check(ok,name,key)
    if engine in (2,7) and "lift" in case:
        # Independently sample the band-limited WAV envelope at reversal
        # peaks and intervening valleys. 3 ms includes the limiter delay.
        filtered=signal.sosfilt(signal.butter(4,[600,3100],fs=48000,btype="band",output="sos"),x,axis=0)
        env=ndimage.uniform_filter1d(np.mean(filtered.reshape(-1,48,2)**2,axis=(1,2)),7)
        win = t[500:1000]
        if engine==2 and "boost" in case:
            v = win[:,6]
            ix = signal.find_peaks(v,distance=22,prominence=2)[0]
            check(len(ix)>=5,name,"too few reversals")
            if len(ix)<4:
                return
            hz=1000/np.diff(ix)
            peak = np.array([env[500+i:510+i].max() for i in ix[:-1]])
            valley = np.array([env[505+i:500+j].min() for i,j in zip(ix,ix[1:])])
            depth = np.median(db(peak/valley))
            start,end = np.median(hz[:3]),hz[-1]
            check(14<=start<=19 and 8<=end<=14 and depth>3,name,"flutter",start,end,depth)
            fi.append(f"{name} pulses={len(ix)} early={start:.1f} late={end:.1f} Hz valley={depth:.1f}dB")
        elif engine==2:
            v = ndimage.gaussian_filter1d(win[:,5],12.)
            ix = signal.find_peaks(v,prominence=v.max()*0.2)[0]
            check(len(ix)==1 and v.max()>0.05 and win[:,6].max()==0,name,"BOV")
            fi.append(f"{name} relief peaks={len(ix)} max={v.max():.3f} kg/s")
        else:
            bypass=win[:,7].max()
            flow=abs(win[:,8]).max()
            check(bypass>0.95 and flow>0.01 and win[-1,3]<win[0,3]*0.1,name,"bypass")
            # Track five pocket openings per snout revolution in the
            # *audio* during coast (5-lobe female snout / 3-lobe male 5:3 = 11.8x/11.6x).
            # Hann-weighted coherent demodulation follows moving pitch cleanly.
            seg=x[28800:48000].reshape(5,3840,2)
            shaft=np.interp(np.arange(28800,48000)/48,np.arange(len(t)),t[:,2])
            phase=np.cumsum(shaft*(5*2*np.pi/60/48000)).reshape(5,3840)
            window=np.hanning(3840)
            amp=np.sum(seg*(np.exp(-1j*phase)*window)[:,:,None],axis=1)*2/window.sum()
            relative=db(np.mean(abs(amp)**2,axis=1)*0.5/np.mean(seg**2,axis=(1,2)))
            check(win[-1,2]<win[0,2] and np.median(relative)>-50,name,"rotor decay")
            fi.append(f"{name} bypass={bypass:.3f} flow={flow:.3f}kg/s shaft={win[0,2]:.0f}->{win[-1,2]:.0f}rpm coast order={np.median(relative):.1f}dB")


for path in sorted(root.glob("F*_m?.wav")):
    measure(path)
by_name={r["name"]:r for r in rows}
check(len(rows)==288,"matrix incomplete",len(rows))
for i in range(1,9):
    for mic in range(4):
        tag=("wot_high","wot_cockpit","wot_bay","wot_high")[mic]
        tags=["idle","coldstart","cruise","wot_mid",tag,"rev_lift","road_g3","valve_closed"]
        if i in (2,7):
            tags.extend(["shift_lift","highboost_wot","highboost_lift","neutral_boost_lift"])
        for case in tags:
            check(f"F{i}_{case}_m{mic}" in by_name,"missing",i,case,mic)
        if i in (1,7,8):
            opened=by_name[f"F{i}_{tag}_m{mic}"]
            drop=by_name[f"F{i}_valve_closed_m{mic}"]["rms_db"]-opened["rms_db"]
            print(f"F{i} mic {mic} valve change {drop:.2f} dB")
            if mic==0:
                check(drop<-3,"rear valve contrast",i)
            if i==7:
                for r in (opened,by_name[f"F7_highboost_wot_m{mic}"]):
                    print(f"{r['name']} 5-lobe order {r['blower_db']:.1f} dB rel total")
                    check(r['blower_db']>-55,r['name'],"missing rotor order")
spurs={f for f,s in lines.items() if len(s)>=4}
check(not spurs,"recurrent lines",spurs)
with (root/"metrics.csv").open("w",newline="") as out:
    writer=csv.DictWriter(out,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
print(*fi,sep="\n")
print("cases",len(rows),"clicks",sum(r["clicks"] for r in rows),"spurs",sorted(spurs))
for k in ["max_step","dc","peak","ultra_db","sfm","hiss_db","line12k","min_gain","max_gain","correlation","min_limiter","gain100_db"]:
    r=(min if k in ("min_gain","correlation","min_limiter") else max)(rows,key=lambda r:r[k])
    print(k,round(float(r[k]),7),r["name"])
print("failed checks",len(errors))
print(*errors[:25],sep="\n")
sys.exit(bool(errors))
