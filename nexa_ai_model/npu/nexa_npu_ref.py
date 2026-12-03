#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : nexa_npu_ref.py
#  Module      : nexa_npu_ref
#  Description : INT8 reference model of nexa_npu (LANES=8): conv, requantisation,
#                ReLU, max-pool, weight packing, limit check and cycle estimate.
#  Version     : 1.1
#  Notes       : - Written from RTL v1.1. NOT yet compared with RTL simulation.
#------------------------------------------------------------------------------
import numpy as np

LANES, IBUF, WBUF, MAX_GROUPS, LB = 8, 16384, 2048, 8, 128

def out_shape(h, w, k1=False, pool=False):
    k = 1 if k1 else 3
    oh, ow = h - k + 1, w - k + 1
    return (oh // 2, ow // 2) if pool else (oh, ow)

def check(h, w, cin, cout, k1=False, pool=False):
    """Limits of ONE hardware run. Returns a list of violations."""
    k = 1 if k1 else 3
    e = []
    if not (k <= w <= 255 and k <= h <= 255): e.append("W/H size")
    if not (1 <= cin <= 255): e.append("CIN")
    if cout % LANES or not (LANES <= cout <= LANES * MAX_GROUPS): e.append("COUT")
    if h * w * cin > IBUF: e.append("exceeds IBUF")
    if cout // LANES * k * k * cin > WBUF: e.append("exceeds WBUF")
    if pool and (min(h, w) - k + 1 < 2 or (w - k + 1) // 2 > LB): e.append("pool")
    return e

def conv(x, wt, bias, shift, relu=True, pool=False):
    """x: int8 [H,W,CIN]; wt: int8 [k,k,CIN,COUT]; bias: int32 [COUT]."""
    k, _, cin, cout = wt.shape
    h, w, c = x.shape
    assert c == cin and 0 <= shift <= 31
    win = np.lib.stride_tricks.sliding_window_view(x.astype(np.int64), (k, k), axis=(0, 1))
    # win: [OH,OW,CIN,ky,kx]
    acc = np.einsum("yxcij,ijco->yxo", win, wt.astype(np.int64)) + bias.astype(np.int64)
    rnd = (1 << (shift - 1)) if shift else 0
    wrap = lambda v: ((v + 2**31) % 2**32) - 2**31      # 32-bit registers
    y = wrap(wrap(acc) + rnd) >> shift
    y = np.clip(y, 0 if relu else -128, 127).astype(np.int8)
    if pool:
        oh, ow = y.shape[0] // 2, y.shape[1] // 2
        y = y[:2 * oh, :2 * ow].reshape(oh, 2, ow, 2, cout).max(axis=(1, 3))
    return y

def pack_weights(wt):
    """[k,k,CIN,COUT] -> bytes in [group][tap][lane] layout."""
    k, _, cin, cout = wt.shape
    t = wt.reshape(k * k * cin, cout // LANES, LANES)    # tap = (ky*k+kx)*CIN+ci
    return t.transpose(1, 0, 2).astype(np.int8).tobytes()

def pack_bias(b):
    return b.astype("<i4").tobytes()

def cycles(h, w, cin, cout, k1=False, pool=False):
    """Lower bound: tap count only, excludes data loading and bus waits."""
    k = 1 if k1 else 3
    return (h - k + 1) * (w - k + 1) * (cout // LANES) * k * k * cin

# (name, CIN, COUT, k1, pool)
BACKBONE = [("conv1", 1, 8, False, True), ("conv2", 8, 16, False, True),
            ("conv3", 16, 32, False, True), ("conv4", 32, 32, False, False),
            ("head", 32, 8, True, False)]

def plan(h=96, w=128, layers=BACKBONE):
    total = 0
    for name, cin, cout, k1, pool in layers:
        oh, ow = out_shape(h, w, k1, pool)
        cyc = cycles(h, w, cin, cout, k1, pool)
        err = check(h, w, cin, cout, k1, pool)
        note = "OK" if not err else ", ".join(err)
        if err == ["exceeds IBUF"]:
            note = "split into %d horizontal strips" % int(np.ceil(h * w * cin / (IBUF * 0.9)))
        print(f"{name:6s} {w:3d}x{h:<3d}x{cin:<2d} -> {ow:3d}x{oh:<3d}x{cout:<2d} {cyc:>9,d} cycles  {note}")
        total += cyc
        h, w = oh, ow
    for f in (50e6, 100e6):
        print(f"  {f/1e6:.0f} MHz: >= {total/f*1e3:.1f} ms/frame (max {f/total:.0f} FPS)")
    return total

if __name__ == "__main__":
    plan()
    rng = np.random.default_rng(0)                       # self-test against plain loops
    x = rng.integers(-128, 128, (7, 9, 3), dtype=np.int8)
    wt = rng.integers(-128, 128, (3, 3, 3, 8), dtype=np.int8)
    b = rng.integers(-1000, 1000, 8, dtype=np.int32)
    y = conv(x, wt, b, 7, relu=False)
    for oy in range(5):
        for ox in range(7):
            for o in range(8):
                a = int(b[o]) + sum(int(x[oy+i, ox+j, c]) * int(wt[i, j, c, o])
                                    for i in range(3) for j in range(3) for c in range(3))
                assert y[oy, ox, o] == max(-128, min(127, (a + 64) >> 7))
    p = pack_weights(wt)
    assert np.int8(np.frombuffer(p, np.int8)[(1*3+2)*3*8 + 1*8 + 5]) == wt[1, 2, 1, 5]
    print("self-test: PASS")
