#!/usr/bin/env python3
"""Scan higher LTE bands; report signal level, spectrum shape, PSS periodicity."""
import sys, time, subprocess, numpy as np
PORT="/dev/cu.usbmodem101"
FS=10e6; L=int(round(66.7e-6*FS))
GAIN=int(sys.argv[2]) if len(sys.argv)>2 else 30

def pss_time(u):
    k=np.arange(62)
    ph=(-np.pi*u*k*(k+1)/62.0) if u%2==0 else (-np.pi*u*k*k/62.0)
    dk=np.exp(1j*ph)
    n=np.arange(L)/FS
    return dk @ np.exp(1j*2*np.pi*np.outer(n,(k-30)*15000.0)).T
def corr(z,p):
    M=1
    while M<len(z)+len(p): M<<=1
    return np.fft.ifft(np.fft.fft(z,M)*np.conj(np.fft.fft(p,M)))[:len(z)]

def cap(freq,out):
    subprocess.run([".venv/bin/python","tools/sdr5_iqdump.py",PORT,str(freq),"150",out,"8",str(GAIN)],capture_output=True)

# higher bands first
freqs=[2110,2140,2170,2550,2600,2655,1930,1960,1845]
print(f"{'MHz':>5} | {'I_std':>5} {'clip%':>5} | {'flat?':>5} | PSS maxratio  peaks>10x  5ms-spaced")
for freq in freqs:
    out=f"/tmp/scan_{freq}.iq"
    cap(freq,out); time.sleep(0.5)
    d=np.fromfile(out,dtype=np.int16)
    if d.size==0: print(f"{freq:>5} | (no data)"); continue
    iq=d.reshape(-1,2).astype(np.float64); I=iq[:,0]
    clip=100*np.sum(np.abs(I)>=1000)/len(I)
    z=I-1j*iq[:,1]; z=z-np.mean(z); N=len(z)
    # spectrum shape: power in center 2MHz vs outer 2MHz
    chunk=z[400000:400000+491520]
    S=np.abs(np.fft.fft(chunk*np.hanning(len(chunk)))); f=np.fft.fftfreq(len(chunk),1/FS)
    cen=np.mean(S[(np.abs(f)>0.3e6)&(np.abs(f)<2e6)]**2)
    out_=np.mean(S[(np.abs(f)>3.5e6)&(np.abs(f)<4.8e6)]**2)
    flat = "NO " if cen>3*out_ else "flat"
    # PSS
    best=None
    for r in [25,29,34]:
        c=np.abs(corr(z,pss_time(r)))**2; med=np.median(c)
        peaks=sorted([i for i in range(1,N-1) if c[i]>10*med and c[i]>=c[i-1] and c[i]>=c[i+1]])
        if best is None or len(peaks)>best[2]: best=(r,float(c.max()/med),len(peaks),peaks)
    r,ratio,npk,peaks=best
    spaced=sum(1 for a in range(len(peaks)-1) if abs(peaks[a+1]-peaks[a]-50000)<800)
    flag="  <== CELL" if spaced>=3 else ""
    print(f"{freq:>5} | {I.std():5.0f} {clip:5.1f} | {flat:>5} | {ratio:6.1f}     {npk:6d}   {spaced}{flag}")
    time.sleep(0.5)
