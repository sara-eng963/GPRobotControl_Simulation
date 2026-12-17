"""Screen V4 CANTST.RX windows against the actual stuffed request (offline only)."""
import sys
from pathlib import Path
from statistics import median


def request(node, index, dlc):
    data = {0x1016: '4016100100000000', 0x6041: '4041600000000000'}[index]
    bits = f'0{0x600+node:011b}000{dlc:04b}' + ''.join(
        f'{x:08b}' for x in bytes.fromhex(data)[:dlc])
    crc = 0
    for bit in bits:
        feedback = (crc >> 14) ^ int(bit)
        crc = ((crc << 1) & 0x7fff) ^ (0x4599 if feedback else 0)
    stuffed = ''
    for bit in bits + f'{crc:015b}':
        stuffed += bit
        if stuffed.endswith(bit * 5):
            stuffed += str(1-int(bit))
    return stuffed + '1'  # CRC delimiter, next bit is ACK


def screen(node, meta, blocks):
    if len(blocks) != int(meta['blocks']):
        return 'incomplete window'
    expected = request(node, int(meta['index'], 16), int(meta['dlc']))
    samples = []
    for tick, duration, levels in blocks:
        # Only the group is timestamped. Interpolation is approximate.
        for i, bit in enumerate(f'{levels:08b}'):
            samples.append(((tick + (i + 0.5)*duration/8)/int(meta['ticks_us']), bit))
    edges = [(a[0]+b[0])/2 for a,b in zip(samples,samples[1:]) if a[1]!=b[1]]
    header = [i for i in range(1,12) if expected[i]!=expected[i-1]]
    # One SOF may already be low at the first sample. Require a consistent
    # identifier alignment and reject ambiguous or poorly sampled frames.
    starts = []
    for offset in (0,1):
        shifts = [e-k for e,k in zip(edges[offset:],header)]
        if len(shifts)==len(header) and max(shifts)-min(shifts)<0.45 and -0.8<median(shifts)<10:
            starts.append(median(shifts))
    if len(starts)!=1:
        return 'SOF uncertain'
    observed = ''
    for i in range(len(expected)+14):
        center = starts[0]+i+0.5
        values = {bit for t,bit in samples if abs(t-center)<0.24}
        observed += values.pop() if len(values)==1 else '?'
    for i,(a,b) in enumerate(zip(expected,observed)):
        if a!=b:
            return f'first difference bit={i} expected={a} observed={b} following={observed[i:i+16]}'
    return f'prefix including CRC matches, ACK bit={len(expected)} level={observed[len(expected)]} following={observed[len(expected)+1:]}'


def fields(line):
    return dict(item.split('=',1) for item in line.split(',')[1:])


def analyze(path):
    meta = None
    for line in path.read_text(encoding='utf-8-sig').splitlines()+['']:
        if line.startswith('PIN,') and meta:
            _,a,b,v=line.split(',')
            blocks.append((int(a),int(b),int(v,16)))
            continue
        if meta:
            print(path.name, 'seq='+meta['seq'], screen(node,meta,blocks))
            meta=None
        if line.startswith('START,'):
            node=int(fields(line)['node'])
        if line.startswith('WINDOW,'):
            meta=fields(line)
            blocks=[]


if __name__=='__main__':
    for arg in sys.argv[1:]:
        analyze(Path(arg))
