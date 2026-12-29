"""Python reference for the many-core demo (manycore/fw/demo.c, docs/learn/66): the Mandelbrot
picture and the heat grid, computed the same way (32-bit integers, arithmetic shifts), with the
same checksums the firmware prints.   python3 manycore/model/mc_model.py"""
COLS, ROWS, MAXIT, FRAC = 64, 32, 96, 12
CX0, DX, CY0, DY = -8192, 166, -4915, 307
HC, HR, NSTEP = 16, 30, 40
M32 = 0xFFFFFFFF


def s32(v):
    v &= M32
    return v - (1 << 32) if v & 0x80000000 else v


def mandel_px(cx, cy):
    zx = zy = 0
    i = 0
    while i < MAXIT:
        zx2, zy2 = s32(zx * zx) >> FRAC, s32(zy * zy) >> FRAC
        if zx2 + zy2 > (4 << FRAC):
            break
        zy = s32((s32(zx * zy) >> (FRAC - 1)) + cy)
        zx = s32(zx2 - zy2 + cx)
        i += 1
    return i


def mandel():
    return [[mandel_px(CX0 + c * DX, CY0 + r * DY) for c in range(COLS)] for r in range(ROWS)]


def mandel_sum(img):
    s = 0
    for row in img:
        for v in row:
            s = (s * 31 + (v & 0xFF)) & M32
    return s


def picture(img):
    pal = " .,:-=+*%"
    return ["".join("@" if i >= MAXIT else pal[i >> 1 if i < 16 else 8] for i in row) for row in img]


def heat_init_row(r):
    row = []
    for c in range(HC):
        v = 0
        if r < 0:
            v = 1000 << 8
        if c == 0 or c == HC - 1:
            v = (r * 37 + c * 11) & 0xFF
        if 0 <= r < HR and 0 < c < HC - 1 and ((r ^ c) & 7) == 0:
            v = 4096
        row.append(v)
    return row


def heat():
    g = [heat_init_row(r - 1) for r in range(HR + 2)]
    for _ in range(NSTEP):
        n = [row[:] for row in g]
        for r in range(1, HR + 1):
            for c in range(1, HC - 1):
                n[r][c] = (g[r - 1][c] + g[r + 1][c] + g[r][c - 1] + g[r][c + 1]) >> 2
        g = n
    s = 0
    for r in range(1, HR + 1):
        for c in range(HC):
            s = (s * 31 + (g[r][c] & M32)) & M32
    return s


if __name__ == "__main__":
    img = mandel()
    print("\n".join(picture(img)))
    print("mandel sum %d heat sum %d" % (mandel_sum(img), heat()))
