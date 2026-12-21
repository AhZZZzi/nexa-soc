#!/usr/bin/env python3
"""Mutation campaign for the nexa_uart core (Icarus Verilog).
Generates mutants of the RTL by small operator / constant changes, runs the regression on
each, and reports which ones SURVIVE (= something the tests do not check).

  python3 ip/nexa_uart/verif/mutate.py [--n 40] [--seed 1] [--out report.md] [--only 6,8,20]

Tiers, cheapest first; a mutant is KILLED at the first tier that fails (or hangs):
  1 core TB with +quick   2 uart1, gps, uart0 port TBs   3 core TB full
A survivor is either a real hole in the tests or an equivalent mutant (no visible effect):
look at each one."""
import os, random, re, subprocess, sys, shutil, tempfile
root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../..'))
ip = os.path.join(root, 'ip')
N = int(sys.argv[sys.argv.index('--n') + 1]) if '--n' in sys.argv else 40
SEED = int(sys.argv[sys.argv.index('--seed') + 1]) if '--seed' in sys.argv else 1
OUT = sys.argv[sys.argv.index('--out') + 1] if '--out' in sys.argv else None
RTL = ['nexa_uart_baud.v', 'nexa_uart_tx.v', 'nexa_uart_rx.v', 'nexa_apb_uart.v']

def mutations(line):
    """yield (description, new_line) for one line of code"""
    code, sep, cmt = line.partition('//')
    def emit(d, new): 
        if new != code: yield d, new + sep + cmt
    for m in re.finditer(r'(?<![=!<>])==(?!=)', code):  yield from emit('== -> !=', code[:m.start()] + '!=' + code[m.end():])
    for m in re.finditer(r'!=(?!=)', code):              yield from emit('!= -> ==', code[:m.start()] + '==' + code[m.end():])
    for m in re.finditer(r'&&', code):                   yield from emit('&& -> ||', code[:m.start()] + '||' + code[m.end():])
    for m in re.finditer(r'\|\|', code):                 yield from emit('|| -> &&', code[:m.start()] + '&&' + code[m.end():])
    for m in re.finditer(r'(?<=\s)&(?=\s)', code):       yield from emit('& -> |', code[:m.start()] + '|' + code[m.end():])
    for m in re.finditer(r'(?<=\s)\|(?=\s)', code):      yield from emit('| -> &', code[:m.start()] + '&' + code[m.end():])
    for m in re.finditer(r'>=', code):                   yield from emit('>= -> >', code[:m.start()] + '>' + code[m.end():])
    for m in re.finditer(r"(\d+)'d(\d+)", code):
        k = int(m.group(2))
        for nk in (k + 1, k - 1):
            if nk >= 0 and nk < 2 ** int(m.group(1)): yield from emit(f"{m.group(0)} -> {m.group(1)}'d{nk}", code[:m.start()] + f"{m.group(1)}'d{nk}" + code[m.end():])
    for m in re.finditer(r"<=\s*1'b([01])", code):       yield from emit(f"<= 1'b{m.group(1)} flipped", code[:m.start()] + f"<= 1'b{1 - int(m.group(1))}" + code[m.end():])
    for m in re.finditer(r"(?<![~\w])~(?=[a-z_])", code): yield from emit('~ removed', code[:m.start()] + code[m.end():])
    for m in re.finditer(r"\s\+\s(?=\d+'d1\b)", code):   yield from emit('+1 -> -1', code[:m.start()] + ' - ' + code[m.end():])

cands = []
for f in RTL:
    lines = open(os.path.join(ip, 'nexa_uart/core/rtl', f)).read().split('\n')
    skip = False
    for i, l in enumerate(lines):
        s = l.strip()
        if '`ifdef FORMAL' in s: skip = True
        if skip and s.startswith('`endif'): skip = False; continue
        if skip or not s or s.startswith('//') or re.match(r'(parameter|localparam|input|output|`|module|endmodule|reg |wire |integer)', s) and 'assign' not in s and '=' not in s.split('//')[0].replace('<=','').replace('==',''): continue
        for d, nl in mutations(l): cands.append((f, i, d, nl))
random.Random(SEED).shuffle(cands)
cands = cands[:N]
if '--only' in sys.argv:                       # re-run chosen mutants (1-based numbers of an earlier run)
    keep = {int(x) for x in sys.argv[sys.argv.index('--only') + 1].split(',')}
    cands = [c for n, c in enumerate(cands, 1) if n in keep]

def run_tb(rtl_dir, tb, extra=(), tout=60):
    files = subprocess.check_output([sys.executable, os.path.join(root, 'scripts/flist.py'), tb[0], 'files'], cwd=root, text=True).split()
    files = [os.path.join(rtl_dir, os.path.basename(f)) if '/nexa_uart/core/rtl/' in f.replace('\\', '/') else f for f in files]
    vvp = os.path.join(rtl_dir, 'sim.vvp')
    c = subprocess.run(['iverilog', '-g2012', '-o', vvp, '-I', 'ip/nexa_common/rtl'] + files + [tb[1]], cwd=root, capture_output=True, text=True)
    if c.returncode != 0: return 'INVALID'
    try:
        r = subprocess.run(['vvp', '-n', vvp] + list(extra), cwd=root, capture_output=True, text=True, timeout=tout)
    except subprocess.TimeoutExpired:
        return 'KILLED (hang)'
    if 'TB RESULT: PASS' in r.stdout: return 'PASS'
    return 'KILLED'
core_tb = ('ip/nexa_uart/core/nexa_uart_core.f', 'ip/nexa_uart/core/tb/tb_nexa_uart.v')
ports = [('ip/nexa_uart/uart1/nexa_uart1.f', 'ip/nexa_uart/uart1/tb/tb_nexa_uart1.v'),
         ('ip/nexa_uart/gps/nexa_uart_gps.f', 'ip/nexa_uart/gps/tb/tb_nexa_uart_gps.v'),
         ('ip/nexa_uart/uart0/nexa_uart0.f', 'ip/nexa_uart/uart0/tb/tb_nexa_uart0.v')]
res = []
for n, (f, i, d, nl) in enumerate(cands, 1):
    tmp = tempfile.mkdtemp(prefix='mut_')
    for rf in RTL: shutil.copy(os.path.join(ip, 'nexa_uart/core/rtl', rf), tmp)
    lines = open(os.path.join(tmp, f)).read().split('\n'); old = lines[i]; lines[i] = nl
    open(os.path.join(tmp, f), 'w').write('\n'.join(lines))
    verdict = run_tb(tmp, core_tb, ['+quick'], tout=60)
    tier = 1
    if verdict == 'PASS':
        tier = 2
        for p in ports:
            verdict = run_tb(tmp, p, tout=40)
            if verdict != 'PASS': break
    if verdict == 'PASS':
        tier = 3; verdict = run_tb(tmp, core_tb, tout=300)
    res.append((f, i + 1, d, old.strip(), nl.strip(), verdict, tier))
    num = n if '--only' not in sys.argv else sorted(keep)[n - 1]
    print(f'[{num}/{len(cands)}] {f}:{i+1} {d}: {verdict} (tier {tier})', flush=True)
    shutil.rmtree(tmp, ignore_errors=True)
surv = [r for r in res if r[5] == 'PASS']; inv = [r for r in res if r[5] == 'INVALID']
valid = len(res) - len(inv)
lines = [f'# nexa_uart mutation campaign', '', f'{len(res)} mutants generated (seed {SEED}), {len(inv)} did not compile, {valid} valid.',
         f'Killed: {valid - len(surv)}   Survived: {len(surv)}   Score: {100.0 * (valid - len(surv)) / max(valid, 1):.1f} %', '',
         '| Killed at tier | count |', '|---|---|'] + [f'| {t} | {sum(1 for r in res if r[6] == t and r[5].startswith("KILLED"))} |' for t in (1, 2, 3)]
if surv:
    lines += ['', '## Survivors (review each: hole in the tests, or equivalent mutant?)', '']
    for f, ln, d, old, new, v, t in surv: lines += [f'* `{f}:{ln}` {d}', f'  * was: `{old}`', f'  * now: `{new}`']
rep = '\n'.join(lines); print('\n' + rep)
if OUT: open(OUT, 'w').write(rep + '\n')
