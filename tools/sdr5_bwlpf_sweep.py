#!/usr/bin/env python3
"""Sweep BW/LPF at a fixed frequency and report PSS + SSS discrimination."""
import sys, time, subprocess, numpy as np, importlib.util

PORT = "/dev/cu.usbmodem101"
FREQ = int(sys.argv[1]) if len(sys.argv) > 1 else 2140

# load the decoder module
spec = importlib.util.spec_from_file_location("dl", "tools/decode_lte.py")
m = importlib.util.module_from_spec(spec); sys.modules["dl"] = m
try: spec.loader.exec_module(m)
except SystemExit: pass

def mseq(taps):
    x=[0]*31; x[4]=1
    for n in range(5,31): x[n]=sum(x[n-t] for t in taps)%2
    return [1 if not b else -1 for b in x]
st=mseq([3,5]); ct=mseq([2,5]); zt=mseq([1,3,4,5])
def sss_freq(nid1,nid2,sub5):
    qp=nid1//30; q=((nid1+qp*(qp+1)//2))//30; mp=nid1+q*(q+1)//2
    m0=mp%31; m1=(m0+mp//31+1)%31
    F=np.zeros(62,dtype=complex)
    for n in range(31):
        F[2*n]=st[(n+(m1 if sub5 else m0))%31]*ct[(n+nid2)%31]
        F[2*n+1]=st[(n+(m0 if sub5 else m1))%31]*ct[(n+nid2+3)%31]*zt[(n+((m1%8) if sub5 else (m0%8)))%31]
    return F
FS=10e6; L=int(round(66.7e-6*FS))
def to_time(F):
    k=np.arange(62)-30.5; t=np.arange(L)/FS
    return F @ np.exp(1j*2*np.pi*np.outer(t,k*15000.0)).T
def zc(r):
    n=np.arange(62); ph=(-np.pi*r*n*(n+1)/62) if r%2==0 else (-np.pi*r*n*n/62)
    return np.exp(1j*ph)
def corr(z,p):
    M=1
    while M<len(z)+len(p): M<<=1
    return np.fft.ifft(np.fft.fft(z,M)*np.conj(np.fft.fft(p,M)))[:len(z)]

def capture(bw, lpf, out):
    subprocess.run([".venv/bin/python","tools/sdr5_iqdump.py",PORT,str(FREQ),"150",out,str(bw),str(lpf)],
                   capture_output=True)

def analyze(path):
    d=np.fromfile(path,dtype=np.int16); iq=d.reshape(-1,2).astype(np.float64)
    z=iq[:,0].astype(np.complex128)-1j*iq[:,1]; N=len(z)
    # PSS
    best=(0,-1,-1)
    for r in [25,29,34]:
        p=np.abs(corr(z,zc(r)))**2; pk=int(np.argmax(p))
        if p[pk]>best[0]: best=(float(p[pk]),pk,r)
    peak,P,root=best; nid2=m.NID2_OF_ROOT[root]
    # SSS discrimination
    peaks=[]
    for nid1 in range(168):
        for sf in (0,1):
            s=to_time(sss_freq(nid1,nid2,sf))
            lo=max(0,P-L-150); hi=min(N-L,P)
            bc=0
            for q in range(lo,hi,1):
                v=np.dot(z[q:q+L],np.conj(s)); bc=max(bc,abs(v)**2)
            peaks.append(bc)
    peaks=np.array(peaks)
    sig=iq[:,0].std(); dc=iq[:,0].mean()
    return peak, P, root, nid2, peaks.max()/np.median(peaks), int(np.argmax(peaks)), sig, dc

combos=[(20,0),(20,4),(20,8),(20,12),(30,8),(12,8),(0,0)]
print(f"{'BW':>4} {'LPF':>4} | {'PSS':>9} {'PSSpos':>7} root nid2 | {'SSSxmed':>8} bestNID1 | I_std dc")
for bw,lpf in combos:
    out=f"/tmp/sweep_{bw}_{lpf}.iq"
    capture(bw,lpf,out)
    try:
        peak,P,root,nid2,ratio,bi,sig,dc=analyze(out)
        print(f"{bw:>4} {lpf:>4} | {peak:9.2e} {P:7d} {root:>4} {nid2:>3} | {ratio:8.1f} {bi//2:>8} | {sig:.0f} {dc:.0f}")
    except Exception as e:
        print(f"{bw:>4} {lpf:>4} | ERROR {e}")
    time.sleep(1)
