import re, subprocess, sys, os, json
# MIL-STD-188-110D Table D-LXIV: required average in-band SNR for BER <= 1e-5.
SPEC = {0:(-6,-1), 1:(-3,3), 2:(0,5), 3:(3,7), 4:(5,10), 5:(6,11), 6:(9,14),
        7:(13,19), 8:(16,23), 9:(19,27), 10:(21,31), 11:(24,None), 12:(30,None),
        13:(6,11)}
SYMSZ = {0:0.0625,1:1,2:1,3:1,4:1,5:1,6:2,7:3,8:4,9:5,10:6,11:6,12:8,13:2}

# Parse the 3 kHz block of iinfo from ctabs.cpp.
src = open('smodem/ctabs.cpp').read()
body = src.split('Iinfo iinfo[12][14][4] = {')[1]
three = body.split('// 3 K')[1].split('// 6 K')[0]
lines = [ln for ln in three.splitlines() if len(re.findall(r'\{\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*\}', ln)) == 4]
assert len(lines) == 14, len(lines)
info = {}
for wn, ln in enumerate(lines):
    triples = re.findall(r'\{\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*\}', ln)
    assert len(triples) == 4, (wn, ln)
    for il, t in enumerate(triples):
        frames, nbits, n_in = (int(x) for x in t)
        if nbits > 0 and n_in > 0:
            info[(wn, il)] = (frames, nbits, n_in)

def ebn0(wn, il, snr_db):
    if snr_db is None or (wn, il) not in info: return None
    _, nbits, n_in = info[(wn, il)]
    R = n_in / nbits
    m = SYMSZ[wn]
    return snr_db - 10*__import__('math').log10(m*R*2400.0/3000.0)

trials = int(os.environ.get('TRIALS', '10'))
margin = float(os.environ.get('MARGIN', '0'))
out = open('obj/spec_matrix.tsv', 'w')
out.write("wn\tilen\tck\tchan\tspec_snr\tebn0\ttrials\tblocks\tbler\tbad_blocks\tber\traw_ber\n")
def run(wn, il, ck, chan, snr, eb, eq=2, trials=10):
    env = dict(os.environ)
    env.update({'APPDRX_EQ': str(eq), 'SAMPLE_CHAN': chan, 'SAMPLE_EBN0': f"{eb:.2f}",
                'SAMPLE_TRIALS': str(trials), 'SAMPLE_ILEN': str(il), 'SAMPLE_CK': str(ck)})
    r = subprocess.run(['./obj/sampletest_ber', '0', str(wn)], capture_output=True, text=True, env=env)
    for line in r.stdout.splitlines():
        if line.startswith('BER '):
            d = dict(kv.split('=') for kv in line.split() if '=' in kv)
            return (int(d['blocks']), int(d['bler']), int(d['bad_blocks']),
                    float(d['ber']), float(d['raw_ber']), line)
    return None

for wn in ([int(os.environ['WN_ONLY'])] if os.environ.get('WN_ONLY') else range(14)):
    for il in range(4):
        if (wn, il) not in info: continue
        for ck in range(2):
            for chan, idx in (('awgn', 0), ('poor', 1)):
                snr = SPEC[wn][idx]
                if snr is None: continue
                eb = ebn0(wn, il, snr + margin)
                res = run(wn, il, ck, chan, snr, eb, 2, trials)
                if res is None:
                    out.write(f"{wn}\t{il}\t{ck}\t{chan}\t{snr}\t{eb}\t0\t0\t0\t0\t\t\n"); continue
                blocks, bler, bad, ber, rber, line = res
                out.write(f"{wn}\t{il}\t{ck}\t{chan}\t{snr}\t{eb:.2f}\t{trials}\t{blocks}\t{bler}\t{bad}\t{ber:.3e}\t{rber:.3e}\n")
                out.flush()
out.close()
print("done")
