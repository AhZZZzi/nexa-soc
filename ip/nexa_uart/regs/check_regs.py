#!/usr/bin/env python3
"""Fail if the RTL or a testbench disagrees with regs/uart_regs.json.
Checks: register offsets (RTL + every TB), INT_STAT bit positions (RTL), VERSION and ID.
Usage: python3 ip/nexa_uart/regs/check_regs.py"""
import json, os, re, sys, glob
here = os.path.dirname(os.path.abspath(__file__)); root = os.path.dirname(here)
spec = json.load(open(os.path.join(here, 'uart_regs.json')))
off = {r['name']: int(r['offset'], 16) for r in spec['registers']}
irq = {f['name']: f['lsb'] for r in spec['registers'] if r['name'] == 'INT_STAT' for f in r['fields']}
bad = 0
def fail(msg):
    global bad; bad += 1; print('MISMATCH:', msg)

# ---- RTL: A_<NAME> = 10'hNNN (word index)
rtl = open(os.path.join(root, 'core/rtl/nexa_apb_uart.v')).read()
for n, v in re.findall(r"\bA_([A-Z_]+)\s*=\s*10'h([0-9A-Fa-f]+)", rtl):
    if n not in off:                fail(f'RTL has register A_{n} not in the spec')
    elif int(v, 16) * 4 != off[n]:  fail(f'RTL A_{n} = {int(v,16)*4:#x}, spec {off[n]:#x}')
for n in off:
    if not re.search(rf"\bA_{n}\b", rtl): fail(f'spec register {n} missing in the RTL')
# ---- RTL: interrupt bit positions I_<NAME> = n
rtl_irq = dict(re.findall(r"\bI_([A-Z_]+)\s*=\s*(\d+)", rtl))
for n, b in irq.items():
    if n not in rtl_irq:            fail(f'RTL has no I_{n}')
    elif int(rtl_irq[n]) != b:      fail(f'RTL I_{n} = {rtl_irq[n]}, spec {b}')
# ---- VERSION / ID
m = re.search(r"IP_VERSION\s*=\s*\{8'd(\d+),\s*8'd(\d+)", rtl)
if not m or (int(m.group(1)), int(m.group(2))) != (spec['version']['major'], spec['version']['minor']):
    fail('RTL IP_VERSION differs from the spec')
if spec['id'].lower().replace('0x', '') not in rtl.lower(): fail('RTL ID 0x5541 not found')
# ---- testbenches: R_<X> = 12'hNNN
tbmap = {'DATA':'DATA','STATUS':'STATUS','CTRL':'CTRL','FRAME':'FRAME','BAUD':'BAUD','IEN':'INT_EN','ISTAT':'INT_STAT',
         'IMASK':'INT_MASKED','FCTL':'FIFO_CTRL','FLVL':'FIFO_LVL','CMD':'CMD','TMO':'RX_TMO','CAP':'CAP','VER':'VERSION'}
tbs = glob.glob(os.path.join(root, '*/tb/*.v'))
for tb in tbs:
    s = open(tb).read()
    for n, v in re.findall(r"\bR_([A-Z]+)\s*=\s*12'h([0-9A-Fa-f]+)", s):
        if n not in tbmap:                 fail(f'{os.path.basename(tb)}: unknown R_{n}')
        elif int(v, 16) != off[tbmap[n]]:  fail(f'{os.path.basename(tb)}: R_{n} = {int(v,16):#x}, spec {off[tbmap[n]]:#x}')
print(f'checked RTL + {len(tbs)} testbenches against the spec:', 'FAIL' if bad else 'OK')
sys.exit(1 if bad else 0)
