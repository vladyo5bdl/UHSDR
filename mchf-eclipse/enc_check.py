import re
ref = open(r"E:\temp\wspr-ref\wsprsim_utils.c").read()
m = re.search(r"pr3\[162\]=\s*\{(.*?)\};", ref, re.S)
pr3 = [int(x) for x in re.findall(r"-?\d+", m.group(1))][:162]
syncBytes = [0xC0,0x8E,0x25,0xE0,0x25,0x02,0xCD,0x1A,0x1A,0xA9,0x2C,0x6A,0x20,0x93,0xB3,0x47,0x05,0x30,0x1A,0xC6,0x00]
sb = [(syncBytes[i//8]>>(7-(i%8)))&1 for i in range(162)]
print("sync match:", sb == pr3)

def parity(v): return bin(v).count("1")&1
def encode_wsprsim(call, grid, dbm):
    # pack_call (from wsprsim_utils.c)
    c6 = list("      ")
    if call[2].isdigit():
        c6[:len(call)] = call
    elif call[1].isdigit():
        c6[1:1+len(call)] = call
    def cc(c):
        if c.isdigit(): return ord(c)-48
        if c==' ': return 36
        return ord(c)-55
    v = [cc(c) for c in c6]
    n = v[0]; n = n*36+v[1]; n = n*10+v[2]
    n = n*27 + (v[3]-10); n = n*27 + (v[4]-10); n = n*27 + (v[5]-10)
    def lc(c):
        if c.isdigit(): return ord(c)-48
        return ord(c)-65
    g = [lc(c) for c in grid[:4]]
    m = (179 - 10*g[0] - g[2])*180 + 10*g[1] + g[3]
    m = m*128 + dbm + 64
    data = [0]*11
    data[0] = 0xFF & (n>>20); data[1] = 0xFF & (n>>12); data[2] = 0xFF & (n>>4)
    data[3] = ((n&0x0F)<<4) + ((m>>18)&0x0F); data[4] = 0xFF & (m>>10); data[5] = 0xFF & (m>>2)
    data[6] = (m & 0x03)<<6
    bits = [(data[i>>3]>>(7-(i&7)))&1 for i in range(162)]  # 88*2 = 176 >= 162
    sym = []
    state = 0
    for i in range(88):
        state = ((state<<1) | ((data[i>>3]>>(7-(i&7)))&1)) & 0xFFFFFFFF
        sym.append(parity(state & 0xF2D05351))
        sym.append(parity(state & 0xE4613C47))
    inter = [0]*162
    p = 0; i = 0
    while p < 162:
        j = int(format(i & 0xFF, "08b")[::-1], 2)
        if j < 162:
            inter[j] = sym[p]; p += 1
        i += 1
    return [2*inter[i] + pr3[i] for i in range(162)]

for msg in [("YO3XYZ","KN34",37),("K1ABC","FN42",33),("F8CHK","JO22",30)]:
    t = encode_wsprsim(*msg)
    print(msg, "".join(str(x) for x in t))

# F8CHK reference port (independent path)
def f8chk(call, loc, dbm):
    call = call.upper()
    if len(call) < 6:
        pass
    c6 = list(call.ljust(6))
    if not c6[2].isdigit():
        c6 = list(" " + call)
        c6 = (c6 + list("      "))[:6]
    def cv(c):
        if '0' <= c <= '9': return ord(c)-48
        if c == ' ': return 36
        return ord(c)-65+10
    n = cv(c6[0]); n = n*36 + cv(c6[1]); n = n*10 + (ord(c6[2])-48)
    n = 27*n + (26 if c6[3]==' ' else ord(c6[3])-65)
    n = 27*n + (26 if c6[4]==' ' else ord(c6[4])-65)
    n = 27*n + (26 if c6[5]==' ' else ord(c6[5])-65)
    m = (179 - 10*(ord(loc[0])-65) - (ord(loc[2])-48))*180 + 10*(ord(loc[1])-65) + ord(loc[3])-48
    m = m*128 + dbm + 64
    c = [0]*11
    c[0] = (n>>20)&0xFF; c[1]=(n>>12)&0xFF; c[2]=(n>>4)&0xFF
    c[3] = ((n & 0xF) << 4) | ((m>>18) & 0xFF)
    c[4] = (m>>10)&0xFF; c[5]=(m>>2)&0xFF; c[6]=((m&3)<<6)&0xFF
    sym = []
    Reg0 = 0
    for j in range(11):
        for i in range(7,-1,-1):
            Reg0 = ((Reg0 << 1) | ((c[j] >> i) & 1)) & 0xFFFFFFFF
            sym.append(parity(Reg0 & 0xF2D05351))
            sym.append(parity(Reg0 & 0xE4613C47))
    inter = [0]*162
    p = 0
    for k in range(256):
        if p >= 162: break
        j = int(format(k, "08b")[::-1], 2)
        if j < 162:
            inter[j] = sym[p]; p += 1
    return [2*inter[i] + pr3[i] for i in range(162)]

for msg in [("YO3XYZ","KN34",37),("K1ABC","FN42",33),("F8CHK","JO22",30)]:
    a = encode_wsprsim(*msg); b = f8chk(*msg)
    print(msg, "match:", a == b)
