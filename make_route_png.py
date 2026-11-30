#!/usr/bin/env python3
"""make_route_svg.py と同じ絵を PNG でも出す（標準ライブラリだけ。見出しと凡例の文字は無し）。

  使い方: python3 make_route_png.py <dump出力.csv> <出力.png> [1mm あたりの px（省略時 0.54）]
"""
import sys, math, zlib, struct

from make_route_svg import load, scene, C, VIEW

if len(sys.argv) < 3:
    sys.exit(__doc__)
src, out = sys.argv[1], sys.argv[2]
K = float(sys.argv[3]) if len(sys.argv) > 3 else 0.54
x0, y0, x1, y1 = VIEW
W, H = int((x1 - x0) * K), int((y1 - y0) * K)
P = lambda x, y: ((x - x0) * K, (y - y0) * K)
buf = bytearray(bytes(C['paper']) * (W * H))


def blend(x, y, col, a):
    if a <= 0 or x < 0 or y < 0 or x >= W or y >= H:
        return
    a = min(a, 1.0)
    o = (y * W + x) * 3
    for i in range(3):
        buf[o + i] = int(buf[o + i] * (1 - a) + col[i] * a + 0.5)


def rect(ax, ay, bx, by, col, a):
    (px, py), (qx, qy) = P(ax, ay), P(bx, by)
    for Y in range(max(0, int(py)), min(H, int(math.ceil(qy)))):
        for X in range(max(0, int(px)), min(W, int(math.ceil(qx)))):
            blend(X, Y, col, a)


def seg(p0, p1, col, w, a):
    r = max(0.6, w * K / 2)
    (ax, ay), (bx, by) = p0, p1
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    for Y in range(int(min(ay, by) - r - 1), int(max(ay, by) + r + 2)):
        for X in range(int(min(ax, bx) - r - 1), int(max(ax, bx) + r + 2)):
            t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((X - ax) * dx + (Y - ay) * dy) / L2))
            d = math.hypot(X - (ax + dx * t), Y - (ay + dy * t))
            blend(X, Y, col, a * max(0.0, min(1.0, r + 0.5 - d)))


def line(pts, col, w, a, dash):
    for i in range(len(pts) - 1):
        q0, q1 = P(*pts[i]), P(*pts[i + 1])
        if dash is None:
            seg(q0, q1, col, w, a)
            continue
        on, off = dash[0] * K, dash[1] * K
        L = math.hypot(q1[0] - q0[0], q1[1] - q0[1])
        t = 0.0
        while t < L:
            t2 = min(L, t + on)
            seg((q0[0] + (q1[0] - q0[0]) * t / L, q0[1] + (q1[1] - q0[1]) * t / L),
                (q0[0] + (q1[0] - q0[0]) * t2 / L, q0[1] + (q1[1] - q0[1]) * t2 / L), col, w, a)
            t = t2 + off


def disc(p, r_mm, fill, outline, w, a):
    cx, cy = P(*p)
    r, hw = r_mm * K, max(0.6, w * K / 2)
    for Y in range(int(cy - r - hw - 1), int(cy + r + hw + 2)):
        for X in range(int(cx - r - hw - 1), int(cx + r + hw + 2)):
            d = math.hypot(X - cx, Y - cy)
            if fill:
                blend(X, Y, fill, a * max(0.0, min(1.0, r + 0.5 - d)))
            if outline:
                blend(X, Y, outline, a * max(0.0, min(1.0, hw + 0.5 - abs(d - r))))


for e in scene(load(src)):
    if e[0] == 'rect':
        rect(*e[1:])
    elif e[0] == 'line':
        line(*e[1:])
    else:
        disc(*e[1:])

raw = b''.join(b'\x00' + bytes(buf[y * W * 3:(y + 1) * W * 3]) for y in range(H))


def chunk(t, d):
    return struct.pack('>I', len(d)) + t + d + struct.pack('>I', zlib.crc32(t + d) & 0xffffffff)


open(out, 'wb').write(b'\x89PNG\r\n\x1a\n'
                      + chunk(b'IHDR', struct.pack('>IIBBBBB', W, H, 8, 2, 0, 0, 0))
                      + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))
print('書き出した:', out, W, H)
