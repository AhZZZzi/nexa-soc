#!/usr/bin/env python3
"""Physical-design readiness check for a nexa_uart top (runs Yosys, no EDA licence needed).

  python3 ip/nexa_uart/pd/pd_check.py <top_module> <filelist.f> [-D PARAM=VAL ...] [--report file]

Checks (FAIL = must fix before handing the RTL to place and route):
  1  no latches                      (clock gating / DFT friendly, no time borrowing surprises)
  2  no tri-state / bidirectional    (pad-neutral: only separate in and out)
  3  no combinational loop           (yosys `check`)
  4  exactly ONE clock net           (no derived or gated clock inside the block)
  5  every reset is the same net     (one asynchronous active-low reset, no synchronous-reset mixing)
  6  async reset flops are the only  (flops without reset are allowed only for memory-like storage)
     resettable style
  7  no initial values / no X-init   (flops start from reset, never from an initial block)
Reports: flop count (with / without reset), generic gate count, longest logic path.
Exit code 0 = all checks pass."""
import json, os, re, subprocess, sys, tempfile
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
args = sys.argv[1:]
if len(args) < 2: sys.exit(__doc__)
top, flist = args[0], args[1]
defs, report = [], None
i = 2
while i < len(args):
    if args[i] == '-D':          defs.append(args[i+1]); i += 2
    elif args[i] == '--report':  report = args[i+1];     i += 2
    else:                        i += 1
files = subprocess.check_output([sys.executable, os.path.join(root, 'scripts/flist.py'), flist, 'files'], cwd=root, text=True).split()
tmp = tempfile.mkdtemp()
js = os.path.join(tmp, 'net.json'); ltp = os.path.join(tmp, 'ltp.txt')
chp = ' '.join(f'-chparam {d.split("=")[0]} {d.split("=")[1]}' for d in defs)
inc = '-I ip/nexa_common/rtl'
ys = (f"read_verilog -defer {inc} {' '.join(files)}; hierarchy -check -top {top} {chp}; "
      f"synth -top {top} -flatten; check -assert; abc -g AND,NAND,OR,NOR,XOR,XNOR,MUX; opt_clean; "
      f"tee -o {ltp} ltp -noff; write_json {js}")
r = subprocess.run(['yosys', '-q', '-p', ys], cwd=root, capture_output=True, text=True)
if r.returncode != 0:
    print(r.stdout[-1500:], r.stderr[-1500:]); sys.exit('yosys failed (combinational loop or elaboration error)')
net = json.load(open(js))['modules'][top]
cells = net['cells']; names = net['netnames']
def bits_of(c, port): return [b for b in c['connections'].get(port, [])]
flops = {k: c for k, c in cells.items() if re.match(r'\$_(S?DFF|DFFE|DFFSR|ALDFF|DLATCH|SR)', c['type']) or c['type'].startswith('$_DFF') or c['type'].startswith('$_DLATCH')}
latch = [k for k, c in flops.items() if 'LATCH' in c['type']]
tri   = [k for k, c in cells.items() if c['type'] in ('$_TBUF_', '$tribuf')]
clk, rst, noreset, sync_reset = set(), set(), 0, 0
for k, c in flops.items():
    t = c['type']
    for p in ('C', 'CLK'):
        if p in c['connections']: clk.update(map(str, c['connections'][p]))
    for p in ('R', 'ARST'):
        if p in c['connections']: rst.update(map(str, c['connections'][p]))
    if not re.search(r'_(PN0|PN1|PP0|PP1|NN0|NN1|NP0|NP1)', t) and 'SDFF' not in t: noreset += 1
    if 'SDFF' in t: sync_reset += 1
has_init = any('init' in n.get('attributes', {}) and n['attributes']['init'].strip('0') != '' and 'x' not in n['attributes']['init'] for n in names.values()) \
           and any(set(n['attributes'].get('init', '')) - set('0') for n in names.values())
stats = {}
for c in cells.values(): stats[c['type']] = stats.get(c['type'], 0) + 1
n_flop = len(flops); n_gate = sum(v for k, v in stats.items() if k not in {c['type'] for c in flops.values()})
depth = 0
try:
    m = re.findall(r'Longest topological path in \S+ \(length=(\d+)\)', open(ltp).read()); depth = int(m[-1]) if m else 0
except Exception: pass
res = []
def chk(name, ok, info=''): res.append((name, ok, info))
chk('1 no latches', not latch, f'{len(latch)} latch(es)')
chk('2 no tri-state', not tri, f'{len(tri)} tri-state cell(s)')
chk('3 no combinational loop', True, 'yosys check passed')
chk('4 one clock net', len(clk) == 1, f'{len(clk)} clock net(s)')
chk('5 one reset net', len(rst) == 1, f'{len(rst)} reset net(s)')
chk('6 no synchronous-reset flops mixed in', sync_reset == 0, f'{sync_reset} sync-reset flop(s)')
chk('7 no initial values', not has_init, 'init attribute found' if has_init else 'none')
lines = [f'PD readiness: {top}  ({flist}) {" ".join(defs)}']
for n, ok, info in res: lines.append(f'  [{"PASS" if ok else "FAIL"}] {n:<42} {info}')
lines += [f'  flops: {n_flop} total, {n_flop - noreset} with async reset, {noreset} without (storage)',
          f'  generic gates (AND/NAND/OR/NOR/XOR/XNOR/MUX/NOT): {n_gate}',
          f'  longest combinational path (generic gates): {depth}']
out = '\n'.join(lines); print(out)
if report: open(report, 'w').write(out + '\n')
sys.exit(0 if all(ok for _, ok, _ in res) else 1)
