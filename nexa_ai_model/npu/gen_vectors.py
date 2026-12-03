#------------------------------------------------------------------------------
#  NEXA-SoC | UAV AI System-on-Chip
#------------------------------------------------------------------------------
#  File        : gen_vectors.py
#  Module      : gen_vectors
#  Description : Runs the proposed network (random weights) on the reference
#                model and writes memory images for tb_nexa_npu_ref.v.
#  Version     : 1.0
#  Notes       : - Output: npu/vectors/{mem_init,mem_exp,runs}.hex
#                - A layer larger than IBUF is split into horizontal strips.
#------------------------------------------------------------------------------
from pathlib import Path
import numpy as np
import nexa_npu_ref as ref

MEM_BYTES = 128 * 1024                       # must match the testbench
rng = np.random.default_rng(1)
mem = np.full(MEM_BYTES, 0xA5, np.uint8)     # fill pattern catches stray writes
top = 0
outputs, runs = [], []

def alloc(n):
    global top
    addr = top
    top += (n + 15) // 8 * 8                 # 8-byte aligned, with guard bytes
    assert top <= MEM_BYTES
    return addr

def put(addr, data):
    mem[addr:addr + len(data)] = np.frombuffer(data, np.uint8)

x = rng.integers(0, 128, (96, 128, 1), dtype=np.int8)       # pixel >> 1
in_addr = alloc(x.size)
put(in_addr, x.tobytes())

for i, (name, cin, cout, k1, pool) in enumerate(ref.BACKBONE):
    k = 1 if k1 else 3
    relu = i != len(ref.BACKBONE) - 1
    wt = rng.integers(-64, 64, (k, k, cin, cout), dtype=np.int8)
    bias = rng.integers(-500, 500, cout, dtype=np.int32)
    # smallest shift that keeps the largest value inside INT8
    win = np.lib.stride_tricks.sliding_window_view(x.astype(np.int64), (k, k), axis=(0, 1))
    peak = np.abs(np.einsum("yxcij,ijco->yxo", win, wt.astype(np.int64)) + bias).max()
    shift = max(0, int(peak).bit_length() - 7)
    y = ref.conv(x, wt, bias, shift, relu, pool)

    w_addr, b_addr = alloc(wt.size), alloc(4 * cout)
    put(w_addr, ref.pack_weights(wt))
    put(b_addr, ref.pack_bias(bias))
    out_addr = alloc(y.size)
    outputs.append((out_addr, y.tobytes()))

    h, w, _ = x.shape
    step = 2 if pool else 1
    total = y.shape[0]                                      # output rows
    max_rows = ref.IBUF // (w * cin)                        # input rows per run
    per = (max_rows - (k - 1)) // step                      # output rows per run
    n = int(np.ceil(total / per))
    done = 0
    for s in range(n):
        rows = (total - done) // (n - s)
        first = done * step
        hs = rows * step + (k - 1)
        if s == n - 1:
            hs = h - first                                  # keep an odd last row
        assert (first * w * cin) % 4 == 0 and not ref.check(hs, w, cin, cout, k1, pool)
        part = ref.conv(x[first:first + hs], wt, bias, shift, relu, pool)
        assert np.array_equal(part, y[done:done + rows])    # strips == whole layer
        dim = w | (hs << 8) | (cin << 16) | (cout << 24)
        quant = shift | (relu << 8) | (pool << 9) | (k1 << 10)
        runs.append([in_addr + first * w * cin, w_addr, b_addr,
                     out_addr + done * y.shape[1] * cout, dim, quant])
        done += rows
    print(f"{name:6s} shift={shift:<2d} runs={n} out={y.shape} nonzero={np.count_nonzero(y)}/{y.size}")
    x, in_addr = y, out_addr

exp = mem.copy()
for addr, data in outputs:
    exp[addr:addr + len(data)] = np.frombuffer(data, np.uint8)

out = Path(__file__).resolve().parent / "vectors"
out.mkdir(exist_ok=True)
def write_words(name, words):
    (out / name).write_text("".join(f"{int(v):08x}\n" for v in words))
write_words("mem_init.hex", mem.view("<u4"))
write_words("mem_exp.hex", exp.view("<u4"))
flat = [len(runs)] + [v for r in runs for v in r]
write_words("runs.hex", flat + [0] * (64 - len(flat)))
print(f"{len(runs)} hardware runs, {top} bytes used -> {out}")
