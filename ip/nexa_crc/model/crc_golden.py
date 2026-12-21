import zlib, binascii, random

def rev(x,n): return int(format(x,'0%db'%n)[::-1],2) if n else 0

def crc_ref(w,poly,init,refin,refout,xor,data):
    """textbook right-aligned Rocksoft model (independent of the hardware structure)"""
    mask=(1<<w)-1; c=init&mask
    for byte in data:
        b = rev(byte,8) if refin else byte
        for i in range(7,-1,-1):
            fb=((c>>(w-1))&1) ^ ((b>>i)&1)
            c=(c<<1)&mask
            if fb: c^=poly&mask
    if refout: c=rev(c,w)
    return (c^xor)&mask

# ---- catalogue check values for b"123456789": (name,w,poly,init,refin,refout,xorout,check)
CAT=[
 ("CRC-32/ISO-HDLC",32,0x04C11DB7,0xFFFFFFFF,1,1,0xFFFFFFFF,0xCBF43926),
 ("CRC-32/MPEG-2",  32,0x04C11DB7,0xFFFFFFFF,0,0,0x00000000,0x0376E6E7),
 ("CRC-32C",        32,0x1EDC6F41,0xFFFFFFFF,1,1,0xFFFFFFFF,0xE3069283),
 ("CRC-16/ARC",     16,0x8005,0x0000,1,1,0x0000,0xBB3D),
 ("CRC-16/CCITT-FALSE",16,0x1021,0xFFFF,0,0,0x0000,0x29B1),
 ("CRC-16/XMODEM",  16,0x1021,0x0000,0,0,0x0000,0x31C3),
 ("CRC-16/KERMIT",  16,0x1021,0x0000,1,1,0x0000,0x2189),
 ("CRC-16/MCRF4XX", 16,0x1021,0xFFFF,1,1,0x0000,0x6F91),
 ("CRC-16/X-25",    16,0x1021,0xFFFF,1,1,0xFFFF,0x906E),
 ("CRC-16/MODBUS",  16,0x8005,0xFFFF,1,1,0x0000,0x4B37),
 ("CRC-8/SMBUS",     8,0x07,0x00,0,0,0x00,0xF4),
 ("CRC-8/DVB-S2",    8,0xD5,0x00,0,0,0x00,0xBC),
 ("CRC-8/MAXIM",     8,0x31,0x00,1,1,0x00,0xA1),
 ("CRC-24/OPENPGP", 24,0x864CFB,0xB704CE,0,0,0x000000,0x21CF02),
 ("CRC-24/BLE",     24,0x00065B,0x555555,1,1,0x000000,0xC25A56),
]
if __name__=="__main__":
    msg=b"123456789"
    print("zlib.crc32 =",hex(zlib.crc32(msg)), " binascii.crc_hqx(init FFFF) =",hex(binascii.crc_hqx(msg,0xFFFF)), " crc_hqx(init 0)=",hex(binascii.crc_hqx(msg,0)))
    bad=0
    for n,w,p,i,ri,ro,x,chk in CAT:
        got=crc_ref(w,p,i,ri,ro,x,msg)
        ok = got==chk; bad+= (not ok)
        print(f"{n:22s} expect {chk:08X} got {got:08X} {'OK' if ok else '<<< MISMATCH'}")
    print("catalogue mismatches:",bad)

# ----------------------------------------------------------------------------
# Hardware-structure model (mirrors rtl/nexa_crc_eng.v + nexa_crc_align.v):
# left-justified 32-bit register, bit-31 feedback, UNROLL bits per clock.
# Run this file to check both models against each other and the catalogue.
# ----------------------------------------------------------------------------
import random as _r
_M32 = 0xFFFFFFFF
class HwEngine:
    def __init__(s, unroll): s.U = unroll; s.crc = 0
    @staticmethod
    def sh(wsel): return 24 - 8 * wsel
    def init_cmd(s, init, wsel): s.crc = (init << s.sh(wsel)) & _M32
    def data_cmd(s, word, nbytes, wsel, poly, refin):
        pj = (poly << s.sh(wsel)) & _M32; sh = 0
        for k in range(4):
            b = (word >> (8 * k)) & 0xFF
            if refin: b = rev(b, 8)
            sh |= b << (24 - 8 * k)
        left = 8 * nbytes
        while left > 0:
            t = s.crc
            for j in range(s.U):
                fb = ((t >> 31) & 1) ^ ((sh >> (31 - j)) & 1)
                t = ((t << 1) & _M32) ^ (pj if fb else 0)
            s.crc = t; sh = (sh << s.U) & _M32; left -= s.U
    def result(s, wsel, refout, xorout):
        w = 8 * (wsel + 1)
        pre = rev(s.crc, 32) if refout else (s.crc >> s.sh(wsel))
        return (pre ^ xorout) & ((1 << w) - 1)

def selftest(trials=3000, seed=7):
    _r.seed(seed); bad = 0
    for _ in range(trials):
        U = _r.choice((1, 2, 4, 8)); ws = _r.randrange(4); w = 8 * (ws + 1)
        poly = _r.getrandbits(32); ini = _r.getrandbits(32); x = _r.getrandbits(32)
        ri = _r.getrandbits(1); ro = _r.getrandbits(1)
        msg = bytes(_r.getrandbits(8) for _ in range(_r.randrange(0, 40)))
        e = HwEngine(U); e.init_cmd(ini, ws); i = 0
        while i < len(msg):
            nb = min(_r.choice((1, 2, 3, 4)), len(msg) - i)
            word = sum(msg[i + k] << (8 * k) for k in range(nb)); e.data_cmd(word, nb, ws, poly, ri); i += nb
        m = (1 << w) - 1
        if e.result(ws, ro, x) != crc_ref(w, poly & m, ini & m, ri, ro, x & m, msg): bad += 1
    return bad
if __name__ == "__main__":
    print("hardware-structure model vs reference, random cases, mismatches:", selftest())
