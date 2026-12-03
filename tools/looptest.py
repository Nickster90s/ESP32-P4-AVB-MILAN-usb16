"""looptest.py <secs> <alsa device> <dir> [rate] [bits]
Plays a random signal on all 16 channels and records all 16 (play.raw, rec.raw).
bits 32 (default; S32_LE, every bit random -- checks the low byte too) or 24 (S24_3LE)."""
import numpy as np, subprocess, sys, time
secs=int(sys.argv[1]); dev=sys.argv[2]; d=sys.argv[3]; NCH=16
RATE=int(sys.argv[4]) if len(sys.argv)>4 else 96000
BITS=int(sys.argv[5]) if len(sys.argv)>5 else 32
n=RATE*secs
rng=np.random.default_rng(1)
if BITS==32:
    x=rng.integers(-(1<<31),(1<<31),size=(n,NCH),dtype=np.int64).astype(np.int32)
    open(d+"/play.raw","wb").write(x.astype("<i4").tobytes())
    fmt=["-D",dev,"-f","S32_LE","-c","16","-r",str(RATE),"-t","raw","-q"]
else:
    x=rng.integers(-(1<<21),(1<<21),size=(n,NCH),dtype=np.int32)
    u=x.astype(np.uint32)&0xFFFFFF
    b=np.zeros((n,NCH,3),np.uint8); b[...,0]=u&255; b[...,1]=(u>>8)&255; b[...,2]=(u>>16)&255
    open(d+"/play.raw","wb").write(b.tobytes())
    fmt=["-D",dev,"-f","S24_3LE","-c","16","-r",str(RATE),"-t","raw","-q"]
rec=subprocess.Popen(["arecord"]+fmt+["-d",str(secs+3),d+"/rec.raw"],stderr=subprocess.PIPE)
time.sleep(1)
pl=subprocess.run(["aplay"]+fmt+[d+"/play.raw"],stderr=subprocess.PIPE)
_,rerr=rec.communicate()
print("aplay:",pl.stderr.decode().strip()[:200],"| arecord:",rerr.decode().strip()[:200])
if BITS==32:
    v=np.fromfile(d+"/rec.raw","<i4"); v=v[:len(v)//NCH*NCH].reshape(-1,NCH)
else:
    r=np.fromfile(d+"/rec.raw",np.uint8); r=r[:len(r)//48*48].reshape(-1,NCH,3).astype(np.int32)
    v=r[...,0]|r[...,1]<<8|r[...,2]<<16; v=np.where(v>=1<<23,v-(1<<24),v)
print("captured %d frames"%len(v))
for c in range(NCH):
    y=v[:,c]; nz=np.flatnonzero(y)
    if len(nz)==0: print("ch%2d: silence"%(c+1)); continue
    # find delay: locate a 64-sample key from the middle of the played signal
    key=x[n//2:n//2+64,c]; 
    pos=-1
    first=y[nz[0]:]
    # search by matching first sample candidates
    cand=np.flatnonzero(y==key[0])
    for p in cand:
        if p+64<=len(y) and np.array_equal(y[p:p+64],key): pos=p; break
    if pos<0:
        # maybe gain/other channel: report correlation only
        which=[k for k in range(NCH) if len(np.flatnonzero(y==x[n//2,k]))]
        print("ch%2d: signal present but not bit-identical to played ch%d"%(c+1,c+1)); continue
    off=pos-n//2                      # capture index of played frame 0
    a=max(0,-off); e=min(n,len(y)-off)
    diff=(y[off+a:off+e]!=x[a:e,c])
    print("ch%2d: bit-exact match, loop delay %d frames = %.2f ms (incl. 1 s start offset), mismatching samples %d of %d"%(c+1,off,(off-RATE)/RATE*1000,int(diff.sum()),e-a))
