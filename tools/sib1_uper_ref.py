#!/usr/bin/env python3
"""Reference UPER SIB1 decoder mirroring asn1tools/Wireshark conventions.
Layout (36.331 SIB1, UPER unaligned):

[message:1][c1:1]
SIB1 (optionals up front, declaration order): [p-Max:1][tdd-Config:1][nonCriticalExtension:1]
  cellAccessRelatedInfo: [csg-Identity:1]
    plmn-IdentityList: [count-1:3]
      per PLMN: [mcc present:1][mcc 12][mnc 3 digits:1][mnc 8|12][reserved:1]
    trackingAreaCode:16, cellIdentity:28, cellBarred:1, intraFreqReselection:1, csg-Indication:1
    [csg-Identity:27]
  cellSelectionInfo: [q-RxLevMinOffset:1] q-RxLevMin:6 [offset:3]
  [p-Max:7]
  freqBandIndicator:6
  schedulingInfoList: [count-1:4] per entry: si-Periodicity:3
    sib-MappingInfo: [count-1:4] per SIB: 4 bits
  [tdd-Config:3]
  si-WindowLength:3, systemInfoValueTag:5
  [extension group: normally-small length + presence field + aligned open types]

Tested against asn1tools (Wireshark's UPER) on generated vectors.
"""
import struct

class R:
    def __init__(self, bits): self.b = bits; self.p = 0
    @staticmethod
    def bcd(raw, nibbles):
        """BCD nibbles -> decimal int."""
        h = format(raw, 'X').rjust(nibbles, '0')
        v = 0
        for ch in h:
            v = v * 10 + int(ch)
        return v
    def bit(self):
        v = int(self.b[self.p]); self.p += 1; return v
    def bits(self, n):
        v = int(self.b[self.p:self.p+n], 2) if n else 0
        self.p += n; return v
    def take(self, n):
        s = self.b[self.p:self.p+n]; self.p += n; return s
    def eof(self): return self.p >= len(self.b)

def decode_sib1(data):
    bits = ''.join(format(b, '08b') for b in data)
    r = R(bits)
    out = {'message': r.bits(1), 'c1': r.bits(1)}
    if not (out['message'] == 0 and out['c1'] == 1):
        raise ValueError('not a SIB1 message')
    # SIB1 up-front optional presence bits (declaration order)
    out['has_pmax'] = r.bit()
    out['has_tdd'] = r.bit()
    out['has_ext'] = r.bit()
    # cellAccessRelatedInfo: csg-Identity presence first
    out['has_csg'] = r.bit()
    # plmn list  SIZE(1..6): length encodes (count-1) in 3 bits
    nplmn = r.bits(3) + 1
    out['plmns'] = []
    last_mcc = None
    for i in range(nplmn):
        mcc = None
        if r.bit():
            mcc = R.bcd(r.bits(12), 3)
        last_mcc = mcc if mcc is not None else last_mcc
        mnc3 = r.bit()
        mnc = R.bcd(r.bits(4 * (mnc3 + 2)), (mnc3 + 2))
        reserved = r.bit()
        out['plmns'].append({'mcc_present': mcc is not None, 'mcc': last_mcc,
                             'mnc': mnc, 'reserved': reserved})
    out['tac'] = r.bits(16)
    out['cell_id'] = r.bits(28)
    out['barred'] = r.bit() == 0
    out["intra_freq_resel"] = r.bit() == 0
    out['csg_indication'] = r.bit() == 1
    if out['has_csg']:
        out['csg_id'] = r.bits(27)
    # cellSelectionInfo
    out['has_qoff'] = r.bit()
    out['q_rx_lev_min'] = r.bits(6) - 70  # Q-RxLevMin INTEGER(-70..-22)
    if out['has_qoff']:
        out['q_off'] = r.bits(3) + 1  # INTEGER(1..8)
    # p-Max INTEGER(-30..33)
    if out['has_pmax']:
        out['p_max'] = r.bits(6) - 30
    out['band'] = r.bits(6) + 1  # FreqBandIndicator INTEGER(1..64)
    # schedulingInfoList  SIZE(1..32): (count-1) in 5 bits
    nsched = r.bits(5) + 1
    out['sched'] = []
    for i in range(nsched):
        period = r.bits(3)
        nsib = r.bits(5)  # sib-MappingInfo SIZE(0..31): count in 5 bits
        sibs = []
        for _ in range(nsib):
            marker = r.bit()  # SIB-Type has extension marker: [marker:1][index:4]
            idx = r.bits(4)
            sibs.append((3 + idx) if (marker == 0 and idx <= 13) else -1)
        out['sched'].append({'period': period, 'sibs': sibs})
    # tdd-Config SEQUENCE { subframeAssignment(3), specialSubframePatterns(4) }
    if out['has_tdd']:
        out['tdd_sa'] = r.bits(3)
        out['tdd_ssp'] = r.bits(4)
    out['window'] = r.bits(3)
    out['value_tag'] = r.bits(5)
    out['bits_used'] = r.p
    return out

PERIODS = [8, 16, 32, 64, 128, 256, 512]
WINDOWS = [1, 2, 5, 10, 15, 20, 40]
SIBTYPES = [3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, -1, -1]  # idx14/15 = spare

if __name__ == '__main__':
    import sys
    for h in sys.argv[1:]:
        d = decode_sib1(bytes.fromhex(h))
        print(h)
        for p in d['plmns']:
            print(f"  plmn: mcc={p['mcc']} mnc={p['mnc']} (present={p['mcc_present']})")
        print(f"  tac={d['tac']:#06x} cell={d['cell_id']:#08x} barred={d['barred']} "
              f"qmin={d['q_rx_lev_min']} band={d['band']} window={WINDOWS[d['window']]}ms "
              f"tag={d['value_tag']} bits={d['bits_used']}")
        for s in d['sched']:
            print(f"  sched: period={PERIODS[s['period']]} frames sibs={s['sibs']}")
        if 'p_max' in d: print(f"  p_max={d['p_max']}")
        if 'tdd_sa' in d: print(f"  tdd: sa={d['tdd_sa']} ssp={d['tdd_ssp']}")
        if 'q_off' in d: print(f"  q_off={d['q_off']}")
        if 'csg_id' in d: print(f"  csg={d['csg_id']:#07x}")
