#!/usr/bin/env python3
"""Generate SIB1 UPER test vectors (asn1tools) and emit tools/sib1_vectors.h
that tools/sib1_c_test.c uses to validate src/main/sdr5/sdr5_sib1.c.

Every vector is cross-checked against tools/sib1_uper_ref.py (the Python
reference decoder) so the emitted C header is only as good as both agree.
"""
import asn1tools, sys
sys.path.insert(0, 'tools')
from sib1_uper_ref import decode_sib1, PERIODS, WINDOWS

spec = asn1tools.compile_files(['/tmp/sib1ref/lte-rrc.asn'], 'uper')
def bs(b, n=None): return (b, (n if n else len(b) * 8))
def bitsval(t):
    b, n = t
    v = int.from_bytes(b, 'big')
    sh = len(b) * 8 - n
    return v >> sh if sh > 0 else v

def make(plmns, tac, cellid, barred, intra, csg=None, qmin=-48, qoff=None,
         pmax=None, band=3, periodicity='rf16', sibs=(), tdd=None, window='ms40', tag=7):
    pl = []
    for (mcc, mnc) in plmns:
        d = {'plmn-Identity': {}, 'cellReservedForOperatorUse': 'notReserved'}
        if mcc is not None:
            d['plmn-Identity']['mcc'] = [int(x) for x in str(mcc)]
        d['plmn-Identity']['mnc'] = [int(x) for x in str(mnc)]
        pl.append(d)
    sib = {
        'cellAccessRelatedInfo': {
            'plmn-IdentityList': pl,
            'trackingAreaCode': bs(tac, 16),
            'cellIdentity': bs(cellid, 28),
            'cellBarred': 'barred' if barred else 'notBarred',
            'intraFreqReselection': 'notAllowed' if intra else 'allowed',
            'csg-Indication': bool(csg),
        },
        'cellSelectionInfo': {'q-RxLevMin': qmin},
        'freqBandIndicator': band,
        'schedulingInfoList': [{'si-Periodicity': periodicity, 'sib-MappingInfo': list(sibs)}],
        'si-WindowLength': window,
        'systemInfoValueTag': tag,
    }
    if csg is not None:
        sib['cellAccessRelatedInfo']['csg-Identity'] = bs(b'\xAB\xCD\xEF\x01', 27)
    if qoff is not None:
        sib['cellSelectionInfo']['q-RxLevMinOffset'] = qoff
    if pmax is not None:
        sib['p-Max'] = pmax
    if tdd is not None:
        sib['tdd-Config'] = tdd
    return {'message': ('c1', ('systemInformationBlockType1', sib))}

CASES = {
    "simple": dict(plmns=[(310, 260)], tac=b'\x12\x34', cellid=b'\x00\xAB\xCD\x01', barred=False, intra=False),
    "pmax": dict(plmns=[(310, 260)], tac=b'\x12\x34', cellid=b'\x00\xAB\xCD\x01', barred=False, intra=False, pmax=23),
    "qoff": dict(plmns=[(310, 260)], tac=b'\x12\x34', cellid=b'\x00\xAB\xCD\x01', barred=False, intra=False, qoff=8),
    "csg": dict(plmns=[(310, 260)], tac=b'\x12\x34', cellid=b'\x00\xAB\xCD\x01', barred=True, intra=True, csg=True, qmin=-60),
    "tdd": dict(plmns=[(262, "01")], tac=b'\x00\x01', cellid=b'\x00\x01\x23\x45', barred=False, intra=False,
                tdd={'subframeAssignment': 'sa4', 'specialSubframePatterns': 'ssp3'}, band=1,
                periodicity='rf256', window='ms1', tag=31),
    "all_opt": dict(plmns=[(262, "01")], tac=b'\x00\x01', cellid=b'\x00\x01\x23\x45', barred=True, intra=True,
                    csg=True, qmin=-60, qoff=8, pmax=-30,
                    tdd={'subframeAssignment': 'sa0', 'specialSubframePatterns': 'ssp0'}, band=1,
                    periodicity='rf8', window='ms40', tag=0),
    "2plmn_inherit": dict(plmns=[(262, "01"), (None, 262)], tac=b'\x00\x02', cellid=b'\x00\x02\x00\x00',
                          barred=False, intra=False, pmax=33, band=3, sibs=('sibType3',), window='ms2', tag=5),
    "3plmn": dict(plmns=[(310, 480), (310, 260), (None, "070")], tac=b'\x00\x03', cellid=b'\x00\x03\x00\x01',
                  barred=False, intra=False, band=2, periodicity='rf64',
                  sibs=('sibType3', 'sibType5', 'sibType6'), window='ms10', tag=9),
    "6plmn": dict(plmns=[(310, 480), (310, 260), (310, "070"), (316, 200), (316, 100), (208, "01")],
                  tac=b'\xFF\xFF', cellid=b'\xFF\xFF\xFF\xFF', barred=False, intra=True, band=64,
                  periodicity='rf512', sibs=(), window='ms15', tag=15),
    "no_sibs": dict(plmns=[(208, "01")], tac=b'\xDE\xAD', cellid=b'\x00\xBE\xEF\x00', barred=True,
                    intra=False, band=5, window='ms5', tag=1),
    "qmin_extremes": dict(plmns=[(505, "02")], tac=b'\x00\x00', cellid=b'\x00\x00\x00\x00', barred=False,
                          intra=False, qmin=-22, band=7, periodicity='rf32', sibs=('sibType3', 'sibType5'),
                          window='ms20', tag=20),
    "many_sibs": dict(plmns=[(310, 260)], tac=b'\x12\x34', cellid=b'\x00\xAB\xCD\x01', barred=False,
                      intra=False, periodicity='rf64',
                      sibs=('sibType3', 'sibType4', 'sibType5', 'sibType7', 'sibType8', 'sibType9'), window='ms10', tag=12),
}

def expected(gt):
    sib = gt['message'][1][1]
    gca = sib['cellAccessRelatedInfo']
    e = {}
    e['n_plmn'] = len(gca['plmn-IdentityList'])
    last = 0
    for g in gca['plmn-IdentityList']:
        gmcc = g['plmn-Identity'].get('mcc')
        if gmcc is not None:
            last = int(''.join(map(str, gmcc)))
        e.setdefault('mcc', []).append(last)
        e.setdefault('mnc', []).append(int(''.join(map(str, g['plmn-Identity']['mnc']))))
        e.setdefault('mnc_digits', []).append(len(g['plmn-Identity']['mnc']))
    e['tac'] = bitsval(gca['trackingAreaCode'])
    e['cell_id'] = bitsval(gca['cellIdentity'])
    e['barred'] = 1 if gca['cellBarred'] == 'barred' else 0
    e['intra'] = 1 if gca['intraFreqReselection'] == 'allowed' else 0
    e['csg_ind'] = 1 if gca['csg-Indication'] else 0
    e['csg_id'] = bitsval(gca['csg-Identity']) if 'csg-Identity' in gca else 0
    e['qmin'] = sib['cellSelectionInfo']['q-RxLevMin']
    e['qoff'] = sib['cellSelectionInfo'].get('q-RxLevMinOffset', 0)
    e['pmax'] = sib.get('p-Max', -128)
    e['band'] = sib['freqBandIndicator']
    gs = sib['schedulingInfoList'][0]
    e['period'] = PERIODS.index(int(gs['si-Periodicity'][2:]))
    e['window'] = sib['si-WindowLength']
    e['tag'] = sib['systemInfoValueTag']
    e['sibs'] = [int(x.split('ype')[1].split('-')[0]) for x in gs['sib-MappingInfo']]
    e['n_sib'] = len(e['sibs'])
    return e

def main():
    preamble = [
        '// Auto-generated by tools/gen_sib1_vectors.py -- do not edit.',
        '#ifndef SIB1_VECTORS_H',
        '#define SIB1_VECTORS_H',
        'typedef struct { const char *name; const char *hex;',
        '  int n_plmn; int mcc[6]; int mnc[6]; int mnc_digits[6];',
        '  unsigned tac; unsigned cell_id; int barred; int intra; int csg_ind; unsigned csg_id;',
        '  int qmin; int qoff; int pmax; int band; int period; const char *window; int tag;',
        '  int n_sib; int sibs[16]; } sib1_vec_t;',
    ]
    body = []
    for name, kw in CASES.items():
        data = make(**kw)
        msg = spec.encode('BCCH-DL-SCH-Message', data, check_constraints=True)
        gt = spec.decode('BCCH-DL-SCH-Message', msg)
        exp = expected(gt)
        mine = decode_sib1(msg)
        assert len(mine['plmns']) == exp['n_plmn']
        for i, m in enumerate(mine['plmns']):
            assert m['mcc'] == exp['mcc'][i], (name, i, 'mcc')
            assert m['mnc'] == exp['mnc'][i], (name, i, 'mnc')
        assert mine['tac'] == exp['tac'], name
        assert mine['cell_id'] == exp['cell_id'], name
        assert mine['barred'] == bool(exp['barred']), name
        assert mine['q_rx_lev_min'] == exp['qmin'], name
        assert mine['band'] == exp['band'], name
        assert mine['value_tag'] == exp['tag'], name
        assert WINDOWS[mine['window']] == int(exp['window'][2:]), name
        assert mine['sched'][0]['sibs'] == exp['sibs'], name
        hexs = msg.hex()
        sibs_c = ','.join(map(str, exp['sibs'])) + ',0' if exp['sibs'] else '0'
        def pad6(lst):
            lst = list(lst) + [0] * (6 - len(lst))
            return ','.join(map(str, lst))
        line = (
            '  { "%s", "%s", %d, {%s}, {%s}, {%s}, %d, %d, %d, %d, %d, %d, '
            '%d, %d, %d, %d, %d, "%s", %d, %d, {%s} },' % (
                name, hexs, exp['n_plmn'],
                pad6(exp['mcc']), pad6(exp['mnc']), pad6(exp['mnc_digits']),
                exp['tac'], exp['cell_id'], exp['barred'], exp['intra'],
                exp['csg_ind'], exp['csg_id'], exp['qmin'], exp['qoff'],
                exp['pmax'], exp['band'], exp['period'], exp['window'],
                exp['tag'], exp['n_sib'], sibs_c))
        body.append(line)

    out = preamble + ['static const sib1_vec_t sib1_vectors[] = {']
    out.extend(body)
    out.append('};')
    out.append('static const int sib1_n_vectors = %d;' % len(body))
    out.append('#endif')
    text = '\n'.join(out) + '\n'
    with open('tools/sib1_vectors.h', 'w') as f:
        f.write(text)
    print('wrote tools/sib1_vectors.h with %d vectors' % len(body))

if __name__ == '__main__':
    main()
