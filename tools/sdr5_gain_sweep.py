#!/usr/bin/env python3
"""Sweep gain at a fixed freq; report clipping, DC offset, PSS periodicity."""
import sys, time, subprocess, numpy as np
PORT="/dev/cu.usbmodem101"
FREQ=int(sys.argv[1]) if len(sys.argv)>1 else 2140

def zc(r):
    n=np.arange(62); ph=(-np.pi*r*n*(n+1)/62) if r%2==0 else (-np.pi*r*n*n/62)
    return np.exp(1j*ph)
def corr(z,p):
    M=1
    while M<len(z)+len(p): M<<=1
    return np.fft.ifft(np.fft.fft(z,M)*np.conj(np.fft.fft(p,M)))[:len(z)]

def cap(gain,lpf,out):
    subprocess.run([".venv/bin/python","tools/sdr5_iqdump.py",PORT,str(FREQ),"150",out,str(lpf),str(gain)],capture_output=True)

print(f"gain | clip%   mean   std   | PSS peaks>10xmed  5ms-spaced?")
for gain in [20,30,40,50,60,70]:
    out=f"/tmp/gain_{gain}.iq"
    cap(gain,8,out)
    d=np.fromfile(out,dtype=np.int16)
    if d.size==0: print(f"{gain:4d} | (no data)"); continue
    iq=d.reshape(-1,2).astype(np.float64)
    I=iq[:,0]
    clip=100*np.sum(np.abs(I)>=1000)/len(I)
    z=I-1j*iq[:,1]
    # PSS periodicity at best root
    best=None
    for r in [25,29,34]:
        c=np.abs(corr(z,zc(r)))**2; med=np.median(c)
        peaks=[i for i in range(1,len(c)-1) if c[i]>10*med]
        if best is None or len(peaks)>best[1]: best=(r,len(peaks),peaks)
    r,npk,peaks=best
    # check 5ms spacing
    spaced=0
    for a in range(len(peaks)-1):
        if abs(peaks[a+1]-peaks[a]-50000)<800: spaced+=1
    print(f"{gain:4d} | {clip:4.1f}  {np.mean(I):6.0f}  {np.std(I):5.0f}  | {npk:14d}  {'YES' if spaced>=3 else 'no'} ({spaced} gaps of ~5ms)")
    time.sleep(1)
