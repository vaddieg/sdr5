#!/usr/bin/env python3
"""Host-side LTE PSS + SSS decoder (float) to verify on-device logic.
Reads .iq (int16 interleaved I,Q), finds the PSS (NID2 + timing), then the
SSS over all 168 groups x 2 subframes -> full PCI.
"""
import numpy as np, sys, math

def zc_pss(root, N=62):
    n = np.arange(N)
    ph = (-math.pi * root * n * (n + 1) / N) if root % 2 == 0 else (-math.pi * root * n * n / N)
    return np.exp(1j * ph)

NID2_OF_ROOT = {34: 0, 25: 1, 29: 2}

def _mseq(taps):
    # x[n] = sum(x[n-t]) mod 2, t in taps; first 5 = [0,0,0,0,1]
    x = np.zeros(31, dtype=int); x[:5] = [0,0,0,0,1]
    for n in range(5, 31):
        x[n] = (sum(x[n-t] for t in taps)) % 2
    return 1 - 2*x

def generate_sss(nid1, nid2):
    q_prime = int(nid1 // 30)
    q = int(((nid1 + q_prime*(q_prime+1)//2)) // 30)
    m_prime = nid1 + q*(q+1)//2
    m0 = m_prime % 31
    m1 = (m0 + int(m_prime//31) + 1) % 31
    s_tilda = _mseq([3, 5])     # x[n]=x[n-3]+x[n-5]
    c_tilda = _mseq([2, 5])     # x[n]=x[n-2]+x[n-5]
    z_tilda = _mseq([1, 3, 4, 5])  # x[n]=x[n-1]+x[n-3]+x[n-4]+x[n-5]
    s0 = np.array([s_tilda[(n+m0)%31] for n in range(31)])
    s1 = np.array([s_tilda[(n+m1)%31] for n in range(31)])
    c0 = np.array([c_tilda[(n+nid2)%31] for n in range(31)])
    c1 = np.array([c_tilda[(n+nid2+3)%31] for n in range(31)])
    def z1(m): return np.array([z_tilda[(n+(m%8))%31] for n in range(31)])
    d_even0 = s0*c0; d_even5 = s1*c0
    d_odd0  = s1*c1*z1(m0); d_odd5 = s0*c1*z1(m1)
    sub0 = np.zeros(62); sub0[::2]=d_even0; sub0[1::2]=d_odd0
    sub5 = np.zeros(62); sub5[::2]=d_even5; sub5[1::2]=d_odd5
    # time-domain (62-point IFFT) for time-domain correlation
    return np.fft.ifft(sub0), np.fft.ifft(sub5)

def correlate(z, p):
    M = 1
    while M < len(z) + len(p): M <<= 1
    return np.fft.ifft(np.fft.fft(z, M) * np.conj(np.fft.fft(p, M)))[:len(z)]

if __name__ == "__main__":
    path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/iq_1870.iq"
    d = np.fromfile(path, dtype=np.int16)
    iq = d.reshape(-1, 2).astype(np.float64)
    z = iq[:,0].astype(np.complex128) - 1j*iq[:,1]
    N = len(z)
    print(f"loaded {N} IQ samples")

    # PSS
    best = (0,-1,-1)
    for r in [25,29,34]:
        p = np.abs(correlate(z, zc_pss(r)))**2
        pk = int(np.argmax(p))
        if p[pk] > best[0]: best = (float(p[pk]), pk, r)
    peak, P, root = best
    nid2 = NID2_OF_ROOT[root]
    print(f"PSS: peak={peak:.3e} @ {P}, root={root} -> NID(2)={nid2}")

    # SSS: search a window around P (SSS is ~1 symbol before the PSS)
    lo = max(0, P-4000); hi = min(N-62, P+4000)
    zw = z[lo:hi]
    best = (0,-1,-1,-1)
    for nid1 in range(168):
        s0, s5 = generate_sss(nid1, nid2)
        for name, s in (("sub0", s0), ("sub5", s5)):
            c = np.abs(correlate(zw, s))**2
            pk = int(np.argmax(c))
            if c[pk] > best[0]:
                best = (float(c[pk]), nid1, name, lo+pk)
    sp, nid1, sf, q = best
    # baseline: median of a wrong-group correlation
    base = float(np.median(np.abs(correlate(zw, generate_sss(77, nid2)[0]))**2))
    print(f"SSS: NID(1)={nid1} ({sf}) peak={sp:.3e} at {q}  peak/base={sp/base:.0f}x")
    print(f"=> PCI = 3*{nid1} + {nid2} = {3*nid1 + nid2}")
